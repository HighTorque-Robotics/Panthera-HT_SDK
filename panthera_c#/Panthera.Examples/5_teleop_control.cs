// 对应 C++: panthera_cpp/robot_cpp/example/5_teleop_control.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=5_teleop_control -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_5_teleop_control
{
    public static int Main(string[] args) => Program.RunExample("5_teleop_control", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        IRobot? leader = context.Leader;
        // 六个关节的零向量，位置单位 rad，速度单位 rad/s。
        double[] zero = new double[6];
        double[] compensationLimit = [15, 30, 30, 15, 5, 5];
        void Check() => context.Check();
        void Wait(double seconds) => context.Wait(seconds);
        if (leader == null)
            throw new ArgumentException("Leader missing");
        {
            double cycleStart = context.Now;
            double nextCycle = cycleStart;
            while (true)
            {
                Check();
                var a = leader.ReadState();
                var f = robot.ReadState();
                var ta = Compensation(leader, a, true, [.15, .12, .12, .12, .04, .04], [.05, .05, .05, .03, .02, .02]);
                if (forceFeedback)
                {
                    var g = robot.Gravity(f.Positions);
                    double[] dead = [.5, 1, 1, .5, .3, .3];
                    for (int i = 0; i < 6; i++)
                    {
                        double d = f.Joints[i].Torque - g[i];
                        if (Math.Abs(d) > dead[i])
                            ta[i] -= .8 * d;
                    }
                }

                leader.Mit(zero, zero, Clip(ta, compensationLimit), zero, zero);
                robot.Mit(a.Positions, a.Velocities, Clip(Compensation(robot, f, true, [.15, .12, .12, .12, .04, .04], [.05, .05, .05, .03, .02, .02]), compensationLimit), [10, 21, 21, 16, 13, 1], [1, 2, 2, .9, .8, .1]);
                double gt = (Math.Abs(a.Gripper.Velocity) < .15 ? 0 : .06 * Math.Sign(a.Gripper.Velocity)) - .5 * f.Gripper.Torque;
                if (Math.Abs(gt) < .2)
                    gt = 0;
                leader.GripperMit(1.5, 0, gt, .2, .02);
                robot.GripperMit(a.Gripper.Position, a.Gripper.Velocity, 0, 4, .4);
                nextCycle += .01;
                Wait(Math.Max(0, nextCycle - context.Now));
            }
        }

        double[] Clip(double[] t, double[] limits) => t.Select((x, i) => Math.Clamp(x, -limits[i], limits[i])).ToArray();
        double[] Compensation(IRobot r, RobotState s, bool friction, double[]? fc = null, double[]? fv = null)
        {
            var g = r.Gravity(s.Positions);
            var f = friction ? r.Friction(s.Velocities, fc ?? [.20, .15, .15, .12, .07, .07], fv ?? [.06, .06, .06, .025, .035, .035], .02) : zero;
            return g.Zip(f, (a, b) => a + b).ToArray();
        }
    }
}
