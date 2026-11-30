// Python parity: 1_moveJ_control.py
namespace Panthera.Examples;
internal static class Example_1_moveJ_control
{
    public static int Main(string[] args) => Program.RunExample("1_moveJ_control", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        c.Robot.ReadState();
        c.Wait(.5);
        c.Robot.ReadState();
        c.Wait(.5);
        Console.WriteLine("回到关节零位");
        CartesianSupport.Move(c, new double[6], 2);
        c.Wait(1);
        int step = 0;
        foreach (var q in new double[][]
        {
            [.5, .8, .8, .3, 0, 0],
            [-.3, 1.2, 1.2, .4, 0, 0],
            [.5, .8, .8, .3, 0, 0]
        }

        )
        {
            CartesianSupport.Move(c, q, step == 1 ? 1.5 : 3);
            Console.WriteLine(step == 1 ? "夹爪动作: 打开" : "夹爪动作: 闭合");
            c.Robot.Gripper(step == 1 ? 1.6 : 0, .5, .5);
            step++;
            c.Wait(2);
        }

        Console.WriteLine("回到关节零位");
        CartesianSupport.Move(c, new double[6], 1);
        c.Wait(4);
    }
}
