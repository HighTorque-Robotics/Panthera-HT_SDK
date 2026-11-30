// 对应 C++: panthera_cpp/robot_cpp/example/3_sin_trajectory_control.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=3_sin_trajectory_control -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_3_sin_trajectory_control
{
    public static int Main(string[] args) => Program.RunExample("3_sin_trajectory_control", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        // 六个关节的零向量，位置单位 rad，速度单位 rad/s。
        double[] zero = new double[6];
        double[] Fill(double value) => Enumerable.Repeat(value, 6).ToArray();
        // 关节最大力矩。
        double[] maxTorque = [21, 36, 36, 21, 10, 10];
        void Check() => context.Check();
        void Wait(double seconds) => context.Wait(seconds);
        double[] center = [-.3, 1.1, 1.1, .2, -.3, 0], amplitude = [.4, .6, .6, .5, .4, 0];
        var(low, high) = robot.Limits();
        double[] demoLow = [-Math.PI, 0, 0, 0, -Math.PI / 2, -Math.PI], demoHigh = [Math.PI, Math.PI, Math.PI, Math.PI / 2, Math.PI / 2, Math.PI];
        for (int i = 0; i < 6; i++)
        {
            low[i] = Math.Max(low[i], demoLow[i]);
            high[i] = Math.Min(high[i], demoHigh[i]);
        }

        for (int i = 0; i < 6; i++)
            amplitude[i] = Math.Max(0, Math.Min(amplitude[i], .8 * Math.Min(center[i] - low[i], high[i] - center[i])));
        Move(zero);
        Move(center);
        {
            double cycleStart = context.Now;
            double nextCycle = cycleStart;
            while (context.Now - cycleStart < 10)
            {
                Check();
                double t = context.Now - cycleStart;
                double w = 2 * Math.PI * .2;
                robot.Position(center.Select((q, i) => q + amplitude[i] * Math.Sin(w * t)).ToArray(), amplitude.Select(a => a * w * Math.Cos(w * t)).ToArray(), maxTorque);
                nextCycle += .002;
                Wait(Math.Max(0, nextCycle - context.Now));
            }
        }

        Move(center);
        Move(zero);
        void Move(double[] q, double duration = 0)
        {
            Check();
            if (duration > 0)
                robot.Sync(q, duration, maxTorque);
            else
                robot.Position(q, Fill(.5), maxTorque);
            double start = context.Now;
            while (true)
            {
                Check();
                var s = robot.ReadState();
                if (s.Joints.Any(j => j.Fault != 0))
                    throw new InvalidOperationException("Motor fault during movement");
                if (s.Positions.Zip(q, (a, b) => Math.Abs(a - b)).Max() <= .1)
                    break;
                if (context.Now - start > Math.Max(15, duration + 5))
                    throw new TimeoutException("Movement did not reach target");
                Wait(.02);
            }

            Wait(.1);
        }
    }
}
