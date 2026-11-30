using Panthera.SDK;

namespace Panthera.Examples;
internal static class ModelTest
{
    internal static void Run(string config)
    {
        using var robot = new PantheraRobot(config, modelOnly: true);
        double[] seed = [0, .7, .7, 0, 0, 0];
        var transform = robot.Forward(seed);
        var jacobian = robot.Jacobian(seed);
        for (int column = 0; column < 6; column++)
        {
            var q = (double[])seed.Clone();
            q[column] += 1e-6;
            var perturbed = robot.Forward(q);
            for (int row = 0; row < 3; row++)
                if (Math.Abs((perturbed[row * 4 + 3] - transform[row * 4 + 3]) / 1e-6 - jacobian[row * 6 + column]) > 1e-4)
                    throw new Exception("Jacobian layout mismatch");
        }

        var velocity = robot.CartesianVelocity(seed, [.01, 0, 0, 0, 0, 0], .01);
        if (velocity.Any(v => !double.IsFinite(v)) || !double.IsFinite(robot.Manipulability(seed)))
            throw new Exception("Invalid math results");
        var end = (double[])transform.Clone();
        end[3] += .001;
        var plan = robot.Plan([transform, end], seed);
        if (plan.Positions.Length < 2 || plan.Positions.Length != plan.Timestamps.Length || plan.Timestamps.Zip(plan.Timestamps.Skip(1), (a, b) => b > a).Any(x => !x))
            throw new Exception("Invalid plan transfer");
        var final = robot.Forward(plan.Positions[^1]);
        if (Math.Abs(final[3] - end[3]) > 2e-4)
            throw new Exception("Plan endpoint mismatch");
        try
        {
            robot.ReadState();
            throw new Exception("ModelOnly unexpectedly read hardware");
        }
        catch (InvalidOperationException)
        {
        }

        Console.WriteLine("PASS actual native model: row-major Jacobian, DLS velocity, manipulability, Cartesian plan transfer, endpoint and ModelOnly guard.");
    }
}
