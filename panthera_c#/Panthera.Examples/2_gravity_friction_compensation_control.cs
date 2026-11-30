// 对应 C++: panthera_cpp/robot_cpp/example/2_gravity_friction_compensation_control.cpp
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_2_gravity_friction_compensation_control
{
    public static int Main(string[] args) => Program.RunExample("2_gravity_friction_compensation_control", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        double[] zero = new double[6];
        double[] torqueLimit = [15, 30, 30, 15, 5, 5];
        double[] fc = [0.20, 0.15, 0.15, 0.12, 0.07, 0.07];
        double[] fv = [0.06, 0.06, 0.06, 0.025, 0.035, 0.035];
        double nextCycle = context.Now;
        while (true)
        {
            context.Check();
            RobotState state = robot.ReadState();
            // 根据当前关节角计算重力补偿。
            double[] torque = robot.Gravity(state.Positions);
            double[] frictionTorque = robot.Friction(state.Velocities, fc, fv, 0.02);
            for (int i = 0; i < 6; i++)
                torque[i] += frictionTorque[i];
            for (int i = 0; i < 6; i++)
                torque[i] = Math.Clamp(torque[i], -torqueLimit[i], torqueLimit[i]);
            // Kp、Kd 为零：发送纯力矩命令。
            robot.Mit(zero, zero, torque, zero, zero);
            nextCycle += 0.01;
            context.Wait(Math.Max(0, nextCycle - context.Now));
        }
    }
}
