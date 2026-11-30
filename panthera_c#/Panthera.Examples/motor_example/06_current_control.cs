// Migrated from motor_example/06_current_control.py. Positions rad; velocities rad/s.
namespace Panthera.Examples;
internal static class Example_motor_06_current_control
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_06_current_control", RunCore);
    static int RunCore(string[] args) => MotorContext.Run(args, Run);
    internal static void Run(MotorContext c)
    {
        while (true)
        {
            c.Check();
            double t = c.Now;
            for (int i = 0; i < c.Count; i++)
                c.Current(i, .4 * Math.Sin(2 * Math.PI * .1 * t));
            c.Send();
            c.Wait(.001);
        }
    }
}
