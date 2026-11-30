// Migrated from motor_example/01_motor_get_status.py. Positions rad; velocities rad/s.
namespace Panthera.Examples;
internal static class Example_motor_01_motor_get_status
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_01_motor_get_status", RunCore);
    static int RunCore(string[] args) => MotorContext.Run(args, Run, true);
    internal static void Run(MotorContext c)
    {
        while (true)
        {
            c.Check();
            c.Show();
            c.Wait(.5);
        }
    }
}
