using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_6_moveL_pos_control
{
    public static int Main(string[] args) => Program.RunExample("6_moveL_pos_control", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        Console.WriteLine("moveL 位置控制：回到关节零位");
        CartesianSupport.Move(c, new double[6]);
        Console.WriteLine("求解初始工作位姿 IK：[0.240, 0, 0.100] m");
        double[] initial = [0, 0, 1, .24, 0, 1, 0, 0, -1, 0, 0, .1, 0, 0, 0, 1];
        CartesianSupport.Move(c, c.Robot.Inverse(initial, c.Robot.ReadState().Positions));
        foreach (var step in new[]
        {
            new[]
            {
                .1,
                0,
                0,
                2
            },
            new[]
            {
                0,
                .08,
                0,
                1.5
            },
            new[]
            {
                -.04,
                -.04,
                .04,
                2
            }
        }

        )
        {
            var start = c.Robot.Forward(c.Robot.ReadState().Positions);
            var end = (double[])start.Clone();
            for (int i = 0; i < 3; i++)
                end[i * 4 + 3] += step[i];
            CartesianSupport.Path(c, [start, end], step[3]);
            c.Wait(.5);
        }

        var origin = c.Robot.Forward(c.Robot.ReadState().Positions);
        var square = new[]
        {
            new[]
            {
                0d,
                0
            },
            new[]
            {
                -.07,
                0
            },
            new[]
            {
                -.07,
                -.07
            },
            new[]
            {
                0,
                -.07
            },
            new[]
            {
                0d,
                0
            }
        }.Select(offset =>
        {
            var pose = (double[])origin.Clone();
            pose[3] += offset[0];
            pose[7] += offset[1];
            return pose;
        }).ToArray();
        Console.WriteLine("正方形路径：边长 0.070 m");
        CartesianSupport.Path(c, square, 3);
        Console.WriteLine("moveL 位置控制：回到关节零位");
        CartesianSupport.Move(c, new double[6]);
    }
}
