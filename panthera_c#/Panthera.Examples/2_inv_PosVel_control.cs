using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_2_inv_PosVel_control
{
    public static int Main(string[] args) => Program.RunExample("2_inv_PosVel_control", args);

    internal static double[][] Preflight(IRobot model)
    {
        double[] seed = new double[6];
        var solutions = new List<double[]>();
        foreach (double z in new[] { .10, .15 })
        {
            // Row-major homogeneous transform: fixed Ry(90 degrees).
            double[] pose = [0, 0, 1, .20, 0, 1, 0, 0, -1, 0, 0, z, 0, 0, 0, 1];
            Console.WriteLine($"预检目标 {solutions.Count + 1}，固定姿态 Ry(90 deg)");
            CartesianSupport.DescribePose(pose);
            seed = model.Inverse(pose, seed);
            Console.WriteLine($"  关节目标 (rad): {CartesianSupport.Values(seed)}");
            solutions.Add(seed);
        }
        return solutions.ToArray();
    }

    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        if (!c.Simulated)
            throw new InvalidOperationException("IK example requires model preflight before hardware connection.");
        Execute(c, Preflight(c.Robot));
    }

    internal static void Execute(Runner c, double[][] targets)
    {
        Console.WriteLine("初始归零");
        CartesianSupport.Move(c, new double[6], 3);
        for (int i = 0; i < targets.Length; ++i)
        {
            Console.WriteLine($"执行目标 {i + 1}");
            CartesianSupport.Move(c, targets[i], 3);
            Console.WriteLine("保持位置 3 s");
            c.Wait(3);
        }
        Console.WriteLine("返回零位");
        CartesianSupport.Move(c, new double[6], 3);
        Console.WriteLine("保持零位 2 s；程序退出后电机停止，请支撑机械臂");
        c.Wait(2);
    }
}
