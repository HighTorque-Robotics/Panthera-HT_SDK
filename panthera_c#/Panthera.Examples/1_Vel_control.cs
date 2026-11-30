// 对应 C++: panthera_cpp/robot_cpp/example/1_Vel_control.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=1_Vel_control -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_1_Vel_control
{
    public static int Main(string[] args) => Program.RunExample("1_Vel_control", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        void Check() => context.Check();
        void Wait(double seconds) => context.Wait(seconds);
        {
            double cycleStart = context.Now;
            double nextCycle = cycleStart;
            while (true)
            {
                Check();
                double t = context.Now - cycleStart;
                robot.Velocity([t % 6 < 3 ? -.2 : .2, 0, 0, 0, 0, 0]);
                nextCycle += .01;
                Wait(Math.Max(0, nextCycle - context.Now));
            }
        }
    }
}
