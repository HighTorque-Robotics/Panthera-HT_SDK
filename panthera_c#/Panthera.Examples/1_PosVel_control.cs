// 对应 C++: panthera_cpp/robot_cpp/example/1_PosVel_control.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=1_PosVel_control -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_1_PosVel_control
{
    public static int Main(string[] args) => Program.RunExample("1_PosVel_control", args);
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
        Move(zero);
        foreach (var q in new double[][]
        {
            [0, 1.2, 1.2, .4, 0, 0],
            [0, .8, .8, .3, 0, 0],
            [0, 1.2, 1.2, .4, 0, 0]
        }

        )
        {
            Move(q);
            robot.Gripper(q[1] > .9 ? 0 : .5, .5, .5);
            Wait(1);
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
