namespace Panthera.Examples;
internal static class Example_7_keyboard_cartesian_vel_control
{
    public static int Main(string[] args) => Program.RunExample("7_keyboard_cartesian_vel_control", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        CartesianSupport.Move(c, [0, .5, .6, 0, 0, 0]);
        double[] smooth = new double[6];
        Console.WriteLine("Focus this console. W/S X; A/D Y; Q/E Z; 1/2 Rx; 3/4 Ry; 5/6 Rz; Esc exit.");
        while (!CartesianSupport.Key(c, 27))
        {
            c.Check();
            var state = c.Robot.ReadState();
            if (state.Joints.Any(j => j.Fault != 0))
                throw new InvalidOperationException("Motor fault");
            var q = state.Positions;
            var t = c.Robot.Forward(q);
            double m = c.Robot.Manipulability(q);
            double scale = Math.Clamp(m / .01, 0, 1), damping = .01 * (1 + Math.Max(0, .01 - m) * 100);
            var input = CartesianSupport.Input(c);
            for (int i = 0; i < 6; i++)
                smooth[i] += .02 * (input[i] * (i < 3 ? .3 : 2) * scale - smooth[i]);
            double[] world = new double[6];
            for (int b = 0; b < 2; b++)
                for (int i = 0; i < 3; i++)
                    for (int j = 0; j < 3; j++)
                        world[b * 3 + i] += t[i * 4 + j] * smooth[b * 3 + j];
            var velocity = c.Robot.CartesianVelocity(q, world, damping).Select((v, i) => Math.Clamp(v, i < 4 ? -2 : -3, i < 4 ? 2 : 3)).ToArray();
            c.Robot.Velocity(velocity);
            c.Wait(.01);
        }

        c.Robot.Velocity(new double[6]);
    }
}
