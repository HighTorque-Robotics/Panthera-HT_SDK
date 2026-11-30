// 对应 C++: panthera_cpp/robot_cpp/example/2_Jointimpendence_control_with_gra_fri_pd.cpp
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_2_Jointimpendence_control_with_gra_fri_pd
{
    public static int Main(string[] args) => Program.RunExample("2_Jointimpendence_control_with_gra_fri_pd", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        IRobot robot = context.Robot;
        double[] desiredPosition = [0, 0.7, 0.7, -0.1, 0, 0];
        double[] desiredVelocity = new double[6];
        double[] zero = new double[6];
        double[] stiffness = [4, 10, 10, 2, 2, 1];
        double[] damping = [0.5, 0.8, 0.8, 0.2, 0.2, 0.1];
        double[] torqueLimit = [10, 20, 20, 10, 5, 5];
        double[] fc = [0.20, 0.15, 0.15, 0.15, 0.04, 0.04];
        double[] fv = [0.06, 0.06, 0.06, 0.03, 0.02, 0.02];
        // 从位置速度模式切换到阻抗控制时，机械臂可能短暂跳动。
        context.Check();
        double[] initialPosition = robot.ReadState().Positions;
        double startupWait = initialPosition.Zip(desiredPosition, (a, b) => Math.Abs(a - b)).Max() / .7 + 1;
        Console.WriteLine("启动定位：位置速度模式，速度 0.7 rad/s");
        robot.Position(desiredPosition, Enumerable.Repeat(.7, 6).ToArray(), CartesianSupport.Torque);
        Console.WriteLine($"到位检测已停用，保持位置模式等待 {startupWait:F2} 秒");
        context.Wait(startupWait);
        Console.WriteLine("等待结束，开始阻抗控制（未验证实际到位）");
        double nextCycle = context.Now;
        while (true)
        {
            context.Check();
            RobotState state = robot.ReadState();
            double[] torque = robot.Gravity(state.Positions);
            double[] frictionTorque = robot.Friction(state.Velocities, fc, fv, 0.02);
            for (int i = 0; i < 6; i++)
            {
                // 外环阻抗：重力 + K*(期望位置-当前位置) + B*(期望速度-当前速度)。
                torque[i] += stiffness[i] * (desiredPosition[i] - state.Joints[i].Position) + damping[i] * (desiredVelocity[i] - state.Joints[i].Velocity);
                torque[i] += frictionTorque[i];
                torque[i] = Math.Clamp(torque[i], -torqueLimit[i], torqueLimit[i]);
            }

            robot.Mit(zero, zero, torque, zero, zero);
            nextCycle += 0.01;
            context.Wait(Math.Max(0, nextCycle - context.Now));
        }
    }
}
