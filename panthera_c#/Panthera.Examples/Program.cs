using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Program
{
    public static readonly string[] Names = ["0_robot_get_state", "0_robot_set_zero", "1_forward_kinematics_test", "1_inverse_kinematics_test", "1_Joints_Sync_Arrival_control", "1_PD_control", "1_PosVel_control", "1_Vel_control", "2_gravity_compensation_control", "2_gravity_friction_compensation_control", "2_inv_PosVel_control", "2_Jointimpendence_control_with_gra_fri_pd", "2_Jointimpendence_control_with_gra_pd", "3_gravity_compensation_with_fk", "3_interpolation_control_nozeroVel", "3_interpolation_control_zeroVel", "3_sin_trajectory_control", "4_impedance_trajectory_control_with_gra_pd", "5_record_trajectory", "5_replay_trajectory", "5_teleop_control", "6_moveL_pos_control", "6_moveL_rotate_control", "7_keyboard_cartesian_pos_control", "7_keyboard_cartesian_vel_control", "3_sin_trajectory_control_with_plot", "1_Joint_PD_control", "1_Joint_PosVel_control", "1_Joint_Vel_control", "1_moveJ_control"];
    public static readonly string[] MotorNames = ["motor_01_motor_get_status", "motor_02_position_control", "motor_03_velocity_control", "motor_04_torque_control", "motor_05_voltage_control", "motor_06_current_control", "motor_07_pos_vel_maxtorque_control", "motor_08_pos_vel_torque_kp_kd_control", "motor_09_set_zero", "motor_motor_control"];
    public static bool ReadOnly(string name) => name is "0_robot_get_state" or "1_forward_kinematics_test" or "1_inverse_kinematics_test";
    public static int RunExample(string name, string[] args) => Main(new[] { name }.Concat(args).ToArray());
    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        try
        {
            if (args.Length == 0 || args[0] is "--list" or "--help")
            {
                Console.WriteLine(string.Join(Environment.NewLine, Names.Concat(MotorNames).Append("5_trajectory_gui")));
                Console.WriteLine("Usage: Panthera.Examples <name> [--config file] [--execute] [--seconds N] [--simulate] [--file trajectory.jsonl] [--leader file] [--force-feedback] [--com COM5] [--leader-com COM6] [--check-com]");
                return 0;
            }

            if (args[0] == "model-test")
            {
                if (args.Length != 2)
                    throw new ArgumentException("model-test CONFIG.yaml");
                ModelTest.Run(args[1]);
                return 0;
            }

            if (args[0] == "self-test")
            {
                SelfTest.Run();
                return 0;
            }

            string name = args[0];
            if (name == "5_trajectory_gui")
                return Example_5_trajectory_gui.Main(args[1..]);
            if (name == "motor_motor_control")
                return Example_motor_motor_control.Main(args[1..]);
            switch (name)
            {
                case "motor_01_motor_get_status":
                    return Example_motor_01_motor_get_status.Main(args[1..]);
                case "motor_02_position_control":
                    return Example_motor_02_position_control.Main(args[1..]);
                case "motor_03_velocity_control":
                    return Example_motor_03_velocity_control.Main(args[1..]);
                case "motor_04_torque_control":
                    return Example_motor_04_torque_control.Main(args[1..]);
                case "motor_05_voltage_control":
                    return Example_motor_05_voltage_control.Main(args[1..]);
                case "motor_06_current_control":
                    return Example_motor_06_current_control.Main(args[1..]);
                case "motor_07_pos_vel_maxtorque_control":
                    return Example_motor_07_pos_vel_maxtorque_control.Main(args[1..]);
                case "motor_08_pos_vel_torque_kp_kd_control":
                    return Example_motor_08_pos_vel_torque_kp_kd_control.Main(args[1..]);
                case "motor_09_set_zero":
                    return Example_motor_09_set_zero.Main(args[1..]);
            }

            if (!Names.Contains(name))
                throw new ArgumentException("Unknown example: " + name);
            using var comOptions = new ComArguments(args[1..], name);
            if (comOptions.CheckOnly) return 0;
            args = new[] { name }.Concat(comOptions.Args).ToArray();
            var options = new Dictionary<string, string>();
            for (int i = 1; i < args.Length; i++)
            {
                string key = args[i];
                if (key is "--execute" or "--simulate" or "--force-feedback")
                    options.Add(key, "true");
                else if (key is "--config" or "--seconds" or "--file" or "--leader")
                {
                    if (++i >= args.Length)
                        throw new ArgumentException("Missing value: " + key);
                    options.Add(key, args[i]);
                }
                else
                    throw new ArgumentException("Unknown option: " + key);
            }

            bool simulated = options.ContainsKey("--simulate");
            if (!simulated && !ReadOnly(name) && !options.ContainsKey("--execute"))
                throw new ArgumentException("This example sends control/calibration commands. Add --execute to run on hardware.");
            double seconds = options.TryGetValue("--seconds", out var sec) ? double.Parse(sec) : simulated ? 1 : double.PositiveInfinity;
            if (seconds <= 0 || double.IsNaN(seconds) || (sec != null && !double.IsFinite(seconds)))
                throw new ArgumentException("--seconds must be finite and positive");
            string config = Path.GetFullPath(options.GetValueOrDefault("--config", Path.Combine(AppContext.BaseDirectory, "robot_param", "Follower.yaml")));
            string? leader = options.GetValueOrDefault("--leader");
            if (name == "5_teleop_control" && !simulated && (leader == null || string.Equals(Path.GetFullPath(leader), config, StringComparison.OrdinalIgnoreCase)))
                throw new ArgumentException("Teleop requires a separate --leader config and different serial ports.");
            string file = Path.GetFullPath(options.GetValueOrDefault("--file", "trajectory_" + DateTime.Now.ToString("yyyyMMdd_HHmmss") + ".jsonl"));
            // Parse and validate the whole replay before opening a robot.
            var frames = name == "5_replay_trajectory" ? Trajectory.Load(file) : null;
            if (name == "5_record_trajectory" && File.Exists(file))
                throw new IOException("Recording file already exists: " + file);
            Example_6_moveL_rotate_control.RotationPlan? rotationPlan = null;
            if (name == "6_moveL_rotate_control")
            {
                using var model = new PantheraRobot(config, modelOnly: true);
                rotationPlan = Example_6_moveL_rotate_control.Preflight(model);
                if (simulated)
                {
                    Console.WriteLine("PASS: full rotation sequence planned and validated; no hardware opened");
                    return 0;
                }
            }
            double[][]? inverseTargets = null;
            if (name == "2_inv_PosVel_control")
            {
                using var model = new PantheraRobot(config, modelOnly: true);
                inverseTargets = Example_2_inv_PosVel_control.Preflight(model);
                if (simulated)
                {
                    Console.WriteLine("PASS: 两个目标逆解预检通过，未连接硬件");
                    return 0;
                }
            }
            using var cancellation = new CancellationTokenSource();
            Console.CancelKeyPress += (s, e) =>
            {
                e.Cancel = true;
                cancellation.Cancel();
            };
            Console.WriteLine(simulated ? "SIMULATION: deterministic command-flow model; no hardware/dynamics validation." : "Connecting: " + config);
            using IRobot robot = simulated ? new SimRobot() : new PantheraRobot(config);
            using IRobot? master = name == "5_teleop_control" ? (simulated ? new SimRobot() : new PantheraRobot(leader!)) : null;
            Console.WriteLine($"例程: {name}，Ctrl+C 退出");
            var context = new Runner(robot, master, simulated, seconds, cancellation.Token);
            try
            {
                if (rotationPlan != null)
                    Example_6_moveL_rotate_control.Execute(context, rotationPlan);
                else if (inverseTargets != null)
                    Example_2_inv_PosVel_control.Execute(context, inverseTargets);
                else
                    context.Run(name, file, frames, options.ContainsKey("--force-feedback"));
            }
            catch (OperationCanceledException)
            {
                Console.WriteLine("Stopped.");
            }
            finally
            {
                if (!ReadOnly(name))
                {
                    try
                    {
                        robot.Stop();
                    }
                    finally
                    {
                        master?.Stop();
                    }
                }
            }

            Console.WriteLine("示例流程结束。");
            return 0;
        }
        catch (Exception ex)
        {
            Console.Error.WriteLine("示例失败: " + ex.Message);
            return 1;
        }
    }
}
