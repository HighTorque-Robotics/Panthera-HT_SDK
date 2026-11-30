// Migrated from motor_example/02_position_control.py. Positions rad; velocities rad/s.
namespace Panthera.Examples;
internal static class Example_motor_02_position_control
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_02_position_control", RunCore);
    static int RunCore(string[] args) => MotorContext.Run(args, Run);
    internal static void Run(MotorContext c)
    {
        while (true)
        {
            c.Check();
            double t = c.Now;
            for (int i = 0; i < c.Count; i++)
                c.Position(i, Math.Sin(2 * Math.PI * .1 * t));
            c.Send();
            c.Wait(.001);
        }
    }
}
