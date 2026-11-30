// Python parity: 1_Joint_PD_control.py
namespace Panthera.Examples;
internal static class Example_1_Joint_PD_control
{
    public static int Main(string[] args) => Program.RunExample("1_Joint_PD_control", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        double[] q = [0, .7, .9, -.1, 0, 0], kp = [4, 10, 10, 2, 2, 1], kd = [.5, .8, .8, .2, .2, .1];
        while (true)
        {
            c.Check();
            c.Robot.Mit(q, new double[6], new double[6], kp, kd);
            c.Robot.Gripper(1.6, .5, .5);
            Console.WriteLine(string.Join(", ", c.Robot.ReadState().Positions));
            c.Wait(1);
        }
    }
}
