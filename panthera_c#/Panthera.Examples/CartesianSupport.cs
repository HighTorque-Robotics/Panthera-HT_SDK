using System.Runtime.InteropServices;
using Panthera.SDK;

namespace Panthera.Examples;
// 共用数学、定时与到位检查；各例程的运动步骤在对应 .cs 文件中。
internal static class CartesianSupport
{
    internal static readonly double[] Kp = [30, 50, 60, 25, 15, 10], Kd = [3, 5, 6, 2.5, 1.5, 1], Torque = [21, 36, 36, 21, 10, 10];
    internal static string Values(IEnumerable<double> values) => "[" + string.Join(", ", values.Select(v => v.ToString("F3", System.Globalization.CultureInfo.InvariantCulture))) + "]";
    internal static void DescribePose(double[] pose)
    {
        Console.WriteLine($"  末端位置 (m): {Values([pose[3], pose[7], pose[11]])}");
        Console.WriteLine($"  旋转矩阵: {Values(pose[..3])}; {Values(pose[4..7])}; {Values(pose[8..11])}");
    }
    internal static double[] Rotate(double[] t, int axis, double angle, bool absolute = false)
    {
        double c = Math.Cos(angle), s = Math.Sin(angle);
        double[] r = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        int a = (axis + 1) % 3, b = (axis + 2) % 3;
        r[a * 3 + a] = r[b * 3 + b] = c;
        r[a * 3 + b] = -s;
        r[b * 3 + a] = s;
        var result = (double[])t.Clone();
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                result[i * 4 + j] = absolute ? r[i * 3 + j] : Enumerable.Range(0, 3).Sum(k => t[i * 4 + k] * r[k * 3 + j]);
        return result;
    }

    internal static void Move(Runner c, double[] q, double duration = 3, bool sync = true)
    {
        c.Check();
        Console.WriteLine($"\n关节运动目标 (rad): {Values(q)}");
        Console.WriteLine(sync ? $"  请求时长: {duration:F3} s" : "  目标速度: 0.500 rad/s");
        if (sync)
            c.Robot.Sync(q, duration, Torque);
        else
            c.Robot.Position(q, Enumerable.Repeat(.5, 6).ToArray(), Torque);
        double start = c.Now, nextReport = start + 1;
        while (true)
        {
            c.Check();
            var state = c.Robot.ReadState();
            if (state.Joints.Any(j => j.Fault != 0))
                throw new InvalidOperationException("Motor fault");
            // Match Python Joint_Pos_Vel/moveJ's default arrival tolerance.
            const double arrivalTolerance = .1;
            var errors = state.Positions.Zip(q, (a, b) => Math.Abs(a - b)).ToArray();
            if (errors.Max() <= arrivalTolerance)
                break;
            if (c.Now - start > duration + 15)
                throw new TimeoutException($"Move did not reach target; tolerance={arrivalTolerance} rad; joint errors (rad): " +
                    string.Join(", ", errors.Select((error, i) => $"J{i + 1}={error:F4}")));
            if(c.Now >= nextReport)
            {
                Console.WriteLine($"  等待到位，最大误差: {errors.Max():F4} rad，已等待 {c.Now-start:F1} s");
                nextReport=c.Now+1;
            }
            c.Wait(.01);
        }
        Console.WriteLine(c.Simulated ? "  模拟目标已更新（未验证实机到位）" : "  反馈到位：所有关节误差 <= 0.1 rad");
        c.Wait(.1);
    }

    internal static void Path(Runner c, double[][] poses, double duration)
    {
        Console.WriteLine($"\n规划笛卡尔路径：位姿数 {poses.Length}，请求时长 {duration:F3} s");
        foreach(var pose in poses) DescribePose(pose);
        var seed = c.Robot.ReadState().Positions;
        // Conservative native timing may need longer than the Python demonstration's duration.
        PlannedTrajectory plan;
        try
        {
            plan = c.Robot.Plan(poses, seed, duration);
        }
        catch (InvalidOperationException ex)when (ex.Message.Contains("duration", StringComparison.OrdinalIgnoreCase))
        {
            Console.WriteLine("Requested duration is too short; using limit-based timing.");
            plan = c.Robot.Plan(poses, seed, 0);
        }

        ExecutePlanned(c, plan);
    }

    internal static void ExecutePlanned(Runner c, PlannedTrajectory plan)
    {
        c.Check();
        var seed = c.Robot.ReadState().Positions;
        if (plan.Positions[0].Zip(seed, (a, b) => Math.Abs(a - b)).Max() > .1)
            throw new InvalidOperationException("Trajectory start mismatch");
        Console.WriteLine($"  样条采样点: {plan.Timestamps.Length}，实际规划时长: {plan.Timestamps[^1]:F3} s，开始执行");
        double start = c.Now, nextReport = start;
        for (int i = 0; i < plan.Timestamps.Length; i++)
        {
            c.Check();
            double delay = start + plan.Timestamps[i] - c.Now;
            if (delay > 0)
                c.Wait(delay);
            var state = c.Robot.ReadState();
            if (state.Joints.Any(j => j.Fault != 0))
                throw new InvalidOperationException("Motor fault");
            var gravity = c.Robot.Gravity(state.Positions).Select((g, j) => Math.Clamp(g, -Torque[j], Torque[j])).ToArray();
            c.Robot.Mit(plan.Positions[i], plan.Velocities[i], gravity, Kp, Kd);
            if(c.Now>=nextReport)
            {
                Console.WriteLine($"  轨迹进度: {100*(i+1)/plan.Timestamps.Length}%");
                nextReport=c.Now+1;
            }
        }
        Console.WriteLine("  轨迹指令发送完成（不代表反馈已到位）");
    }

    [DllImport("user32.dll")]
    static extern short GetAsyncKeyState(int key);
    [DllImport("user32.dll")]
    static extern IntPtr GetForegroundWindow();
    [DllImport("kernel32.dll")]
    static extern IntPtr GetConsoleWindow();
    internal static bool Key(Runner c, int key) => !c.Simulated && GetForegroundWindow() == GetConsoleWindow() && (GetAsyncKeyState(key) & 0x8000) != 0;
    internal static double[] Input(Runner c) => new[]
    {
        'W',
        'A',
        'Q',
        '1',
        '3',
        '5'
    }.Zip(new[] { 'S', 'D', 'E', '2', '4', '6' }, (p, n) => (Key(c, p) ? 1d : 0) - (Key(c, n) ? 1d : 0)).ToArray();
}
