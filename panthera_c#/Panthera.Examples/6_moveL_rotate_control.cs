using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_6_moveL_rotate_control
{
    internal sealed record RotationPlan(double[] Initial, PlannedTrajectory[] Segments);
    public static int Main(string[] args) => Program.RunExample("6_moveL_rotate_control", args);

    // Model-only planning: no state reads or control commands are allowed here.
    internal static RotationPlan Preflight(IRobot model)
    {
        Console.WriteLine("moveL 姿态控制：完整路径预检，工作位置 [0.320, 0, 0.250] m，圆锥倾角 15 deg");
        double[] target = [1, 0, 0, .32, 0, 1, 0, 0, 0, 0, 1, .25, 0, 0, 0, 1];
        var initial = model.Inverse(target, new double[6]);
        var seed = initial;
        var pose = model.Forward(seed);
        var segments = new List<PlannedTrajectory>();
        void Add(double[] end, double duration, string label)
        {
            Console.WriteLine($"预检 {label}，请求时长 {duration:F3} s");
            CartesianSupport.DescribePose(end);
            PlannedTrajectory plan;
            try
            {
                try { plan = model.Plan([pose, end], seed, duration); }
                catch (InvalidOperationException ex) when (ex.Message.Contains("duration", StringComparison.OrdinalIgnoreCase))
                {
                    plan = model.Plan([pose, end], seed, 0);
                }
            }
            catch (Exception ex)
            {
                throw new InvalidOperationException($"Preflight failed at {label}: {ex.Message}. No hardware opened; no motion sent.", ex);
            }
            if (plan.Positions.Length == 0 || plan.Timestamps.Length != plan.Positions.Length ||
                plan.Positions[0].Zip(seed, (a, b) => Math.Abs(a - b)).Max() > .1)
                throw new InvalidOperationException($"Preflight: invalid trajectory at {label}; no hardware opened.");
            seed = plan.Positions[^1];
            pose = model.Forward(seed);
            segments.Add(plan);
            Console.WriteLine($"Preflight OK: {label}，采样点 {plan.Timestamps.Length}，规划时长 {plan.Timestamps[^1]:F3} s");
        }
        Add(CartesianSupport.Rotate(pose, 2, Math.PI / 4, true), 3, "Z rotation");
        Add(CartesianSupport.Rotate(pose, 1, Math.PI / 4), 3, "local Y rotation");
        Add(CartesianSupport.Rotate(pose, 0, -Math.PI / 4), 3, "local X rotation");
        Add(CartesianSupport.Rotate(pose, 0, 0, true), 3, "identity rotation");
        // 15-degree cone with yaw cancellation, matching the C++ example.
        for (int i = 0; i < 8; ++i)
        {
            double angle = 2 * Math.PI * i / 8;
            var end = CartesianSupport.Rotate(pose, 2, angle, true);
            end = CartesianSupport.Rotate(end, 1, Math.PI / 12);
            end = CartesianSupport.Rotate(end, 2, -angle);
            Add(end, 1.5, $"cone step {i + 1}/8");
        }
        return new RotationPlan(initial, segments.ToArray());
    }

    // The generic self-test uses SimRobot; hardware runs must use Program's preflight.
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        if (!c.Simulated)
            throw new InvalidOperationException("Rotation sequence requires preflight before hardware connection.");
        Execute(c, Preflight(c.Robot));
    }

    internal static void Execute(Runner c, RotationPlan plan)
    {
        CartesianSupport.Move(c, new double[6]);
        CartesianSupport.Move(c, plan.Initial, 1.5);
        for (int i = 0; i < plan.Segments.Length; ++i)
        {
            Console.WriteLine($"执行姿态段 {i+1}/12");
            CartesianSupport.ExecutePlanned(c, plan.Segments[i]);
            c.Wait(i < 4 ? 1 : .5);
        }
        CartesianSupport.Move(c, new double[6]);
    }
}
