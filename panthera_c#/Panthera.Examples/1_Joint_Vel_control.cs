// Python parity: 1_Joint_Vel_control.py
namespace Panthera.Examples;
internal static class Example_1_Joint_Vel_control
{
    public static int Main(string[] args) => Program.RunExample("1_Joint_Vel_control", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        while (true)
        {
            c.Check();
            double[] v = new double[6];
            v[0] = c.Now % 6 < 3 ? -.2 : .2;
            c.Robot.Velocity(v);
            Console.WriteLine($"Target velocity {v[0]} position {c.Robot.ReadState().Positions[0]}");
            c.Wait(.1);
        }
    }
}
