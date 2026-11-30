// Migrated from motor_example/09_set_zero.py. Positions rad; velocities rad/s.
namespace Panthera.Examples;
internal static class Example_motor_09_set_zero
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_09_set_zero", RunCore);
    static int RunCore(string[] args) => MotorContext.Run(args, Run);
    internal static void Run(MotorContext c)
    {
        while (c.Now < 5)
        {
            c.Show();
            c.Wait(.5);
        }

        c.SetZero();
        c.Wait(1);
        c.Reset();
        c.Wait(1);
        while (true)
        {
            c.Show();
            c.Wait(.5);
        }
    }
}
