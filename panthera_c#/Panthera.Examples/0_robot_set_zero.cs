// 对应 C++: panthera_cpp/robot_cpp/example/0_robot_set_zero.cpp
// 独立入口: dotnet run --project Panthera.Examples.csproj -p:Example=0_robot_set_zero -- [参数]
// Program.RunExample 统一解析配置、创建 PantheraRobot 并在退出时释放；下面是本例程的完整算法。
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_0_robot_set_zero
{
    public static int Main(string[] args) => Program.RunExample("0_robot_set_zero", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        robot.SetZero();
        Console.WriteLine("Current pose saved as zero.");
    }
}
