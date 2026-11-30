// 对应 C++: panthera_cpp/robot_cpp/example/4_impedance_trajectory_control_with_gra_pd.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=4_impedance_trajectory_control_with_gra_pd -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_4_impedance_trajectory_control_with_gra_pd
{
    public static int Main(string[] args) => Program.RunExample("4_impedance_trajectory_control_with_gra_pd", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        // 六个关节的零向量，位置单位 rad，速度单位 rad/s。
        double[] zero = new double[6];
        // 关节最大力矩。
        double[] maxTorque = [21, 36, 36, 21, 10, 10];
        void Check() => context.Check();
        void Wait(double seconds) => context.Wait(seconds);
        double[][] points = [zero, [0, .9, .9, -.1, 0, 0], [0, 1.4, 1.1, -.5, 0, 0], [0, .9, .9, -.1, 0, 0]];
        for (int i = 1; i < points.Length; i++)
        {
            int j = i;
            {
                double cycleStart = context.Now;
                double nextCycle = cycleStart;
                while (context.Now - cycleStart < 3)
                {
                    Check();
                    double t = context.Now - cycleStart;
                    var s = PantheraRobot.Interpolate(points[j - 1], points[j], 3, Math.Min(t, 3));
                    Impedance(s.Position, s.Velocity, false, [2, 4, 8, 1, 1, 1], [.5, 1, 1.4, .1, .1, .1], maxTorque);
                    nextCycle += .005;
                    Wait(Math.Max(0, nextCycle - context.Now));
                }
            }
        }

        {
            double holdStart = context.Now;
            double holdNextCycle = holdStart;
            while (true)
            {
                Check();
                Impedance(points[^1], zero, false, [2, 4, 8, 1, 1, 1], [.5, 1, 1.4, .1, .1, .1], maxTorque);
                holdNextCycle += .005;
                Wait(Math.Max(0, holdNextCycle - context.Now));
            }
        }

        double[] Clip(double[] t, double[] limits) => t.Select((x, i) => Math.Clamp(x, -limits[i], limits[i])).ToArray();
        double[] Compensation(IRobot r, RobotState s, bool friction, double[]? fc = null, double[]? fv = null)
        {
            var g = r.Gravity(s.Positions);
            var f = friction ? r.Friction(s.Velocities, fc ?? [.20, .15, .15, .12, .07, .07], fv ?? [.06, .06, .06, .025, .035, .035], .02) : zero;
            return g.Zip(f, (a, b) => a + b).ToArray();
        }

        void Impedance(double[] q, double[] v, bool friction, double[]? k = null, double[]? b = null, double[]? limits = null)
        {
            var s = robot.ReadState();
            k ??= [4, 10, 10, 2, 2, 1];
            b ??= [.5, .8, .8, .2, .2, .1];
            var t = Compensation(robot, s, friction, [.20, .15, .15, .15, .04, .04], [.06, .06, .06, .03, .02, .02]);
            for (int i = 0; i < 6; i++)
                t[i] += k[i] * (q[i] - s.Joints[i].Position) + b[i] * (v[i] - s.Joints[i].Velocity);
            robot.Mit(zero, zero, Clip(t, limits ?? [10, 20, 20, 10, 5, 5]), zero, zero);
        }
    }
}
