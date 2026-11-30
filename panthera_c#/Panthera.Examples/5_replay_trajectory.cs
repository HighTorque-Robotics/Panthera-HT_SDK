// 对应 C++: panthera_cpp/robot_cpp/example/5_replay_trajectory.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=5_replay_trajectory -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_5_replay_trajectory
{
    public static int Main(string[] args) => Program.RunExample("5_replay_trajectory", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        // 六个关节的零向量，位置单位 rad，速度单位 rad/s。
        double[] zero = new double[6];
        double[] Fill(double value) => Enumerable.Repeat(value, 6).ToArray();
        // 关节最大力矩。
        double[] maxTorque = [21, 36, 36, 21, 10, 10];
        double[] compensationLimit = [15, 30, 30, 15, 5, 5];
        void Check() => context.Check();
        void Wait(double seconds) => context.Wait(seconds);
        frames ??= Trajectory.Load(file);
        Move(frames[0].pos);
        Wait(2);
        double start = context.Now;
        foreach (var f in frames)
        {
            Check();
            if (f.t > context.Now - start)
                Wait(f.t - (context.Now - start));
            var s = robot.ReadState();
            robot.Mit(f.pos, f.vel, Clip(Compensation(robot, s, true, [.15, .12, .12, .12, .04, .04], [.05, .05, .05, .03, .02, .02]), compensationLimit), [10, 21, 21, 6, 5, 1], [1, 2, 2, .9, .7, .1]);
            if (f.gripper_pos.HasValue)
                robot.GripperMit(f.gripper_pos.Value, f.gripper_vel ?? 0, 0, 5, .5);
        }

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

        double[] Clip(double[] t, double[] limits) => t.Select((x, i) => Math.Clamp(x, -limits[i], limits[i])).ToArray();
        double[] Compensation(IRobot r, RobotState s, bool friction, double[]? fc = null, double[]? fv = null)
        {
            var g = r.Gravity(s.Positions);
            var f = friction ? r.Friction(s.Velocities, fc ?? [.20, .15, .15, .12, .07, .07], fv ?? [.06, .06, .06, .025, .035, .035], .02) : zero;
            return g.Zip(f, (a, b) => a + b).ToArray();
        }
    }
}
