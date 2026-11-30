// 对应 C++: panthera_cpp/robot_cpp/example/1_PD_control.cpp
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_1_PD_control
{
    public static int Main(string[] args) => Program.RunExample("1_PD_control", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        double[] targetPosition = [0.0, 0.7, 0.7, -0.1, 0.0, 0.0];
        double[] zeroVelocity = new double[6];
        double[] zeroTorque = new double[6];
        double[] kp = [4.0, 10.0, 10.0, 2.0, 2.0, 1.0];
        double[] kd = [0.5, 0.8, 0.8, 0.2, 0.2, 0.1];
        double nextCycle = context.Now;
        while (true)
        {
            context.Check();
            // 对应 C++ robot.posVelTorqueKpKd(pos1, zero_vel, zero_torque, kp, kd)。
            robot.Mit(targetPosition, zeroVelocity, zeroTorque, kp, kd);
            RobotState state = robot.ReadState();
            for (int i = 0; i < state.Joints.Length; i++)
            {
                JointState joint = state.Joints[i];
                Console.WriteLine($"关节{i + 1}: 位置={joint.Position, 7:F3} rad, " + $"速度={joint.Velocity, 7:F3} rad/s, 力矩={joint.Torque, 7:F3}");
            }

            Console.WriteLine(new string ('-', 60));
            // 与 C++ PD 例程一致，每秒执行一次。
            nextCycle += 1.0;
            context.Wait(Math.Max(0, nextCycle - context.Now));
        }
    }
}
