// 对应 C++: panthera_cpp/robot_cpp/example/3_interpolation_control_zeroVel.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=3_interpolation_control_zeroVel -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_3_interpolation_control_zeroVel
{
    public static int Main(string[] args) => Program.RunExample("3_interpolation_control_zeroVel", args);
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
        double[][] points = [zero, [-.6, .7, .90, .2, -.3, -.2], [-.4, 1.4, 1.8, .5, -.7, .2], [-.2, .8, 1.2, .7, 0, .4], [-.4, 1.4, 1.8, .5, -.7, .2], [-.6, .7, .90, .2, -.3, -.2]];
        double[] durations = [1.2, 1, 1, 1, 1.2];
        Move(zero);
        for (int i = 1; i < points.Length; i++)
        {
            int j = i;
            double d = durations[i - 1];
            {
                double cycleStart = context.Now;
                double nextCycle = cycleStart;
                while (context.Now - cycleStart < d)
                {
                    Check();
                    double t = context.Now - cycleStart;
                    var s = PantheraRobot.Interpolate(points[j - 1], points[j], d, Math.Min(t, d), zero, zero, 7);
                    robot.Position(s.Position, s.Velocity, Fill(10));
                    nextCycle += .01;
                    Wait(Math.Max(0, nextCycle - context.Now));
                }
            }

            robot.Position(points[i], zero, Fill(10));
        }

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
