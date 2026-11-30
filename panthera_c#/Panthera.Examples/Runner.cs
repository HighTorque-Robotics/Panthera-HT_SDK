using System.Diagnostics;
using Panthera.SDK;

namespace Panthera.Examples;
// 只处理运行时间、取消和测试时钟；运动算法在各个同名例程文件内。
internal sealed class Runner(IRobot robot, IRobot? leader, bool simulated, double seconds, CancellationToken token)
{
    public IRobot Robot => robot;
    public bool Simulated => simulated;
    public IRobot? Leader => leader;

    readonly Stopwatch clock = Stopwatch.StartNew();
    double virtualTime;
    public double Now => simulated ? virtualTime : clock.Elapsed.TotalSeconds;

    public void Check()
    {
        token.ThrowIfCancellationRequested();
        if (Now >= seconds)
            throw new OperationCanceledException();
    }

    public void Wait(double delay)
    {
        Check();
        if (simulated)
            virtualTime += Math.Max(delay, .001);
        else if (token.WaitHandle.WaitOne(TimeSpan.FromSeconds(Math.Min(Math.Max(delay, 0), Math.Max(0, seconds - Now)))))
            token.ThrowIfCancellationRequested();
        Check();
    }

    public void Run(string name, string file, List<Frame>? frames = null, bool forceFeedback = false)
    {
        switch (name)
        {
            case "0_robot_get_state":
                Example_0_robot_get_state.Run(this, file, frames, forceFeedback);
                break;
            case "0_robot_set_zero":
                Example_0_robot_set_zero.Run(this, file, frames, forceFeedback);
                break;
            case "1_forward_kinematics_test":
                Example_1_forward_kinematics_test.Run(this, file, frames, forceFeedback);
                break;
            case "1_inverse_kinematics_test":
                Example_1_inverse_kinematics_test.Run(this, file, frames, forceFeedback);
                break;
            case "1_Joints_Sync_Arrival_control":
                Example_1_Joints_Sync_Arrival_control.Run(this, file, frames, forceFeedback);
                break;
            case "1_PD_control":
                Example_1_PD_control.Run(this, file, frames, forceFeedback);
                break;
            case "1_PosVel_control":
                Example_1_PosVel_control.Run(this, file, frames, forceFeedback);
                break;
            case "1_Vel_control":
                Example_1_Vel_control.Run(this, file, frames, forceFeedback);
                break;
            case "2_gravity_compensation_control":
                Example_2_gravity_compensation_control.Run(this, file, frames, forceFeedback);
                break;
            case "2_gravity_friction_compensation_control":
                Example_2_gravity_friction_compensation_control.Run(this, file, frames, forceFeedback);
                break;
            case "2_inv_PosVel_control":
                Example_2_inv_PosVel_control.Run(this, file, frames, forceFeedback);
                break;
            case "2_Jointimpendence_control_with_gra_fri_pd":
                Example_2_Jointimpendence_control_with_gra_fri_pd.Run(this, file, frames, forceFeedback);
                break;
            case "2_Jointimpendence_control_with_gra_pd":
                Example_2_Jointimpendence_control_with_gra_pd.Run(this, file, frames, forceFeedback);
                break;
            case "3_gravity_compensation_with_fk":
                Example_3_gravity_compensation_with_fk.Run(this, file, frames, forceFeedback);
                break;
            case "3_interpolation_control_nozeroVel":
                Example_3_interpolation_control_nozeroVel.Run(this, file, frames, forceFeedback);
                break;
            case "3_interpolation_control_zeroVel":
                Example_3_interpolation_control_zeroVel.Run(this, file, frames, forceFeedback);
                break;
            case "3_sin_trajectory_control":
                Example_3_sin_trajectory_control.Run(this, file, frames, forceFeedback);
                break;
            case "4_impedance_trajectory_control_with_gra_pd":
                Example_4_impedance_trajectory_control_with_gra_pd.Run(this, file, frames, forceFeedback);
                break;
            case "5_record_trajectory":
                Example_5_record_trajectory.Run(this, file, frames, forceFeedback);
                break;
            case "5_replay_trajectory":
                Example_5_replay_trajectory.Run(this, file, frames, forceFeedback);
                break;
            case "5_teleop_control":
                Example_5_teleop_control.Run(this, file, frames, forceFeedback);
                break;
            case "6_moveL_pos_control":
                Example_6_moveL_pos_control.Run(this, file, frames, forceFeedback);
                break;
            case "6_moveL_rotate_control":
                Example_6_moveL_rotate_control.Run(this, file, frames, forceFeedback);
                break;
            case "7_keyboard_cartesian_pos_control":
                Example_7_keyboard_cartesian_pos_control.Run(this, file, frames, forceFeedback);
                break;
            case "7_keyboard_cartesian_vel_control":
                Example_7_keyboard_cartesian_vel_control.Run(this, file, frames, forceFeedback);
                break;
            case "3_sin_trajectory_control_with_plot":
                Example_3_sin_trajectory_control_with_plot.Run(this, file, frames, forceFeedback);
                break;
            case "1_Joint_PD_control":
                Example_1_Joint_PD_control.Run(this, file, frames, forceFeedback);
                break;
            case "1_Joint_PosVel_control":
                Example_1_Joint_PosVel_control.Run(this, file, frames, forceFeedback);
                break;
            case "1_Joint_Vel_control":
                Example_1_Joint_Vel_control.Run(this, file, frames, forceFeedback);
                break;
            case "1_moveJ_control":
                Example_1_moveJ_control.Run(this, file, frames, forceFeedback);
                break;
            default:
                throw new ArgumentException(name);
        }
    }
}
