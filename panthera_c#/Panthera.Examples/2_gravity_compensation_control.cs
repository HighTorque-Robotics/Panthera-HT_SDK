// 对应 C++: panthera_cpp/robot_cpp/example/2_gravity_compensation_control.cpp
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_2_gravity_compensation_control
{
    public static int Main(string[] args) => Program.RunExample("2_gravity_compensation_control", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        double[] zero = new double[6];
        double[] torqueLimit = [15, 30, 30, 15, 5, 5];
        Console.WriteLine("重力补偿已启动，按 Ctrl+C 退出；力矩单位 Nm，每 0.5 s 显示一次。");
        double nextReport=context.Now;
        double nextCycle = context.Now;
        while (true)
        {
            context.Check();
            RobotState state = robot.ReadState();
            // 根据当前关节角计算重力补偿。
            double[] torque = robot.Gravity(state.Positions);
            for (int i = 0; i < 6; i++)
                torque[i] = Math.Clamp(torque[i], -torqueLimit[i], torqueLimit[i]);
            // Kp、Kd 为零：发送纯力矩命令。
            robot.Mit(zero, zero, torque, zero, zero);
            robot.GripperMit(0, 0, 0, 0, 0);
            if(context.Now>=nextReport) { Console.WriteLine("重力补偿力矩 (Nm): " + CartesianSupport.Values(torque)); nextReport=context.Now+.5; }
            nextCycle += 0.01;
            context.Wait(Math.Max(0, nextCycle - context.Now));
        }
    }
}
