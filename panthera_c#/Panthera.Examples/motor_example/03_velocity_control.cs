// Migrated from motor_example/03_velocity_control.py. Positions rad; velocities rad/s.
namespace Panthera.Examples;
internal static class Example_motor_03_velocity_control
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_03_velocity_control", RunCore);
    static int RunCore(string[] args) => MotorContext.Run(args, Run);
    internal static void Run(MotorContext c)
    {
        while (true)
        {
            c.Check();
            double t = c.Now;
            for (int i = 0; i < c.Count; i++)
                c.Velocity(i, t % 6 < 3 ? -.2 : .2);
            c.Send();
            c.Wait(.001);
        }
    }
}
