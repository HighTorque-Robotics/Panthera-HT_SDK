// 对应 C++: panthera_cpp/robot_cpp/example/3_gravity_compensation_with_fk.cpp
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_3_gravity_compensation_with_fk
{
    public static int Main(string[] args) => Program.RunExample("3_gravity_compensation_with_fk", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        double[] zero = new double[6];
        double[] torqueLimit = [15, 30, 30, 15, 5, 5];
        double nextCycle = context.Now;
        double nextPrint = context.Now;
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
            if (context.Now >= nextPrint)
            {
                double[] transform = robot.Forward(state.Positions);
                Console.WriteLine("末端变换矩阵：");
                for (int row = 0; row < 4; row++)
                    Console.WriteLine(string.Join(" ", transform.Skip(row * 4).Take(4).Select(x => x.ToString("F5"))));
                nextPrint = context.Now + 0.5;
            }

            nextCycle += 0.01;
            context.Wait(Math.Max(0, nextCycle - context.Now));
        }
    }
}
