// 对应 C++: panthera_cpp/robot_cpp/example/0_robot_get_state.cpp
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_0_robot_get_state
{
    // 公共入口解析 --config，创建 PantheraRobot，并注册 Ctrl+C 退出处理。
    public static int Main(string[] args) => Program.RunExample("0_robot_get_state", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        // 实机时这是 new PantheraRobot(config) 创建的对象；--simulate 时使用测试对象。
        IRobot robot = context.Robot;
        Console.WriteLine("机器人状态获取程序已启动，按 Ctrl+C 退出。");
        double nextPrint = context.Now;
        while (true)
        {
            context.Check();
            // 调用 C# SDK 类获取六个关节及夹爪的最新反馈。
            RobotState state = robot.ReadState();
            Console.WriteLine("\n" + new string ('=', 50));
            Console.WriteLine("机械臂状态信息");
            Console.WriteLine(new string ('=', 50));
            for (int i = 0; i < state.Joints.Length; i++)
            {
                JointState joint = state.Joints[i];
                Console.WriteLine($"关节{i + 1}: 位置={joint.Position, 7:F3} rad, " + $"速度={joint.Velocity, 7:F3} rad/s, 力矩={joint.Torque, 7:F3}, " + $"模式={joint.Mode}, 故障码=0x{joint.Fault:X2}");
            }

            JointState gripper = state.Gripper;
            Console.WriteLine($"夹爪: 位置={gripper.Position, 7:F3} rad, " + $"速度={gripper.Velocity, 7:F3} rad/s, " + $"模式={gripper.Mode}, 故障码=0x{gripper.Fault:X2}");
            // 保留用户要求的 0.5 秒打印周期，可被 Ctrl+C 中断。
            nextPrint += 0.5;
            context.Wait(Math.Max(0, nextPrint - context.Now));
        }
    }
}
