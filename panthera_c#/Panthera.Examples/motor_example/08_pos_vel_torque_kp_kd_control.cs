// Migrated from motor_example/08_pos_vel_torque_kp_kd_control.py. Positions rad; velocities rad/s.
namespace Panthera.Examples;
internal static class Example_motor_08_pos_vel_torque_kp_kd_control
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_08_pos_vel_torque_kp_kd_control", RunCore);
    static int RunCore(string[] args) => MotorContext.Run(args, Run);
    internal static void Run(MotorContext c)
    {
        while (true)
        {
            c.Check();
            double t = c.Now;
            for (int i = 0; i < c.Count; i++)
                c.Mit(i, Math.PI * Math.Sin(2 * Math.PI * .1 * t), .2 * Math.PI * Math.PI * Math.Cos(2 * Math.PI * .1 * t), 0, 2, .5);
            c.Send();
            c.Wait(.001);
        }
    }
}
