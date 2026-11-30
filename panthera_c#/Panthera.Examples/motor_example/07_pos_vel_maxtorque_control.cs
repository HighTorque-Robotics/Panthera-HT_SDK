// Migrated from motor_example/07_pos_vel_maxtorque_control.py. Positions rad; velocities rad/s.
namespace Panthera.Examples;
internal static class Example_motor_07_pos_vel_maxtorque_control
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_07_pos_vel_maxtorque_control", RunCore);
    static int RunCore(string[] args) => MotorContext.Run(args, Run);
    internal static void Run(MotorContext c)
    {
        while (true)
        {
            c.Check();
            double t = c.Now;
            for (int i = 0; i < c.Count; i++)
                c.PositionVelocity(i, t % 6 < 3 ? 1 : 0, .5, 3);
            c.Send();
            c.Wait(.001);
        }
    }
}
