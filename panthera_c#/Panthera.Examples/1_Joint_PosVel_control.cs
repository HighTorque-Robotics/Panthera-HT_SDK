// Python parity: 1_Joint_PosVel_control.py
namespace Panthera.Examples;
internal static class Example_1_Joint_PosVel_control
{
    public static int Main(string[] args) => Program.RunExample("1_Joint_PosVel_control", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        Console.WriteLine("回到关节零位");
        CartesianSupport.Move(c, new double[6], 3, false);
        c.Wait(1);
        int step = 0;
        foreach (var q in new double[][]
        {
            [0, 1.2, 1.2, .4, 0, 0],
            [0, .8, .8, .3, 0, 0],
            [0, 1.2, 1.2, .4, 0, 0]
        }

        )
        {
            CartesianSupport.Move(c, q, 3, false);
            Console.WriteLine(step == 1 ? "夹爪动作: 打开" : "夹爪动作: 闭合");
            c.Robot.Gripper(step == 1 ? 1.6 : 0, .5, .5);
            step++;
            c.Wait(2);
        }

        Console.WriteLine("回到关节零位");
        CartesianSupport.Move(c, new double[6], 3, false);
        c.Wait(4);
    }
}
