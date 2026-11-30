namespace Panthera.Examples;
internal static class Example_7_keyboard_cartesian_pos_control
{
    public static int Main(string[] args) => Program.RunExample("7_keyboard_cartesian_pos_control", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        CartesianSupport.Move(c, [0, .5, .6, 0, 0, 0]);
        var q = c.Robot.ReadState().Positions;
        var target = c.Robot.Forward(q);
        Console.WriteLine("Focus this console. W/S X; A/D Y; Q/E Z; 1/2 Rx; 3/4 Ry; 5/6 Rz; Esc exit.");
        while (!CartesianSupport.Key(c, 27))
        {
            c.Check();
            var keys = CartesianSupport.Input(c);
            if (keys.Any(x => x != 0))
            {
                var next = (double[])target.Clone();
                for (int i = 0; i < 3; i++)
                    next[4 * i + 3] += .005 * keys[i];
                for (int i = 0; i < 3; i++)
                    next = CartesianSupport.Rotate(next, i, .03 * keys[i + 3]);
                try
                {
                    var candidate = c.Robot.Inverse(next, q);
                    if (candidate.Zip(q, (a, b) => Math.Abs(a - b)).Max() > .2)
                        throw new InvalidOperationException("IK jump rejected");
                    q = candidate;
                    target = next;
                }
                catch (InvalidOperationException ex)
                {
                    Console.WriteLine(ex.Message);
                }
            }

            var state = c.Robot.ReadState();
            if (state.Joints.Any(j => j.Fault != 0))
                throw new InvalidOperationException("Motor fault");
            c.Robot.Mit(q, new double[6], c.Robot.Gravity(state.Positions), CartesianSupport.Kp, CartesianSupport.Kd);
            c.Wait(.01);
        }
    }
}
