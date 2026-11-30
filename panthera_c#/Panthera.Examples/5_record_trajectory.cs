// 对应 C++: panthera_cpp/robot_cpp/example/5_record_trajectory.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=5_record_trajectory -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;
using System.Text.Json;

namespace Panthera.Examples;
internal static class Example_5_record_trajectory
{
    public static int Main(string[] args) => Program.RunExample("5_record_trajectory", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        // 六个关节的零向量，位置单位 rad，速度单位 rad/s。
        double[] zero = new double[6];
        double[] compensationLimit = [15, 30, 30, 15, 5, 5];
        void Check() => context.Check();
        void Wait(double seconds) => context.Wait(seconds);
        using (var writer = new StreamWriter(new FileStream(file, FileMode.CreateNew, FileAccess.Write, FileShare.Read)))
        {
            double cycleStart = context.Now;
            double nextCycle = cycleStart;
            while (true)
            {
                Check();
                double t = context.Now - cycleStart;
                var s = robot.ReadState();
                robot.Mit(zero, zero, Clip(Compensation(robot, s, true, [.15, .12, .12, .12, .07, .07], [.05, .05, .05, .025, .035, .035]), compensationLimit), zero, zero);
                writer.WriteLine(JsonSerializer.Serialize(new Frame(t, s.Positions, s.Velocities, s.Gripper.Position, s.Gripper.Velocity)));
                if ((int)(t * 100) % 100 == 0)
                    writer.Flush();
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
