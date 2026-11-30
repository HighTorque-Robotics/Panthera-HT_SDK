using Panthera.SDK;
using System.Text.Json;

namespace Panthera.Examples;
// Command-flow test double only. It intentionally does not model mechanical dynamics.
internal sealed class SimRobot : IRobot
{
    double[] q = new double[6], v = new double[6], torque = new double[6];
    double grip;
    public int Commands { get; private set; }
    public bool ZeroGripperCommand { get; private set; }

    bool closed;
    void Guard()
    {
        ObjectDisposedException.ThrowIf(closed, this);
    }

    void Validate(params double[][] values)
    {
        Guard();
        foreach (var a in values)
            PantheraRobot.Validate(a);
        Commands++;
    }

    public RobotState ReadState()
    {
        Guard();
        return new(q.Select((p, i) => new JointState(p, v[i], torque[i], 0, 0)).ToArray(), new(grip, 0, 0, 0, 0));
    }

    public void Stop()
    {
        Guard();
        v = new double[6];
        Commands++;
    }

    public void SetZero()
    {
        Guard();
        q = new double[6];
        Commands++;
    }

    public void Position(double[] p, double[] velocity, double[] limits)
    {
        Validate(p, velocity, limits);
        q = (double[])p.Clone();
        v = (double[])velocity.Clone();
    }

    public void Velocity(double[] velocity)
    {
        Validate(velocity);
        v = (double[])velocity.Clone();
    }

    public void Mit(double[] p, double[] velocity, double[] t, double[] kp, double[] kd)
    {
        Validate(p, velocity, t, kp, kd);
        if (kp.Any(x => x > 0))
            q = (double[])p.Clone();
        v = (double[])velocity.Clone();
        torque = (double[])t.Clone();
    }

    public void Sync(double[] p, double duration, double[] limits) => Position(p, new double[6], limits);
    public void Gripper(double position, double velocity, double limit)
    {
        Guard();
        if (!double.IsFinite(position + velocity + limit))
            throw new ArgumentException();
        grip = position;
        Commands++;
        ZeroGripperCommand |= position == 0;
    }

    public void GripperMit(double p, double v, double t, double kp, double kd) => Gripper(p, v, t);
    public double[] Forward(double[] p)
    {
        Validate(p);
        return[1, 0, 0, p[0], 0, 1, 0, p[1], 0, 0, 1, p[2], 0, 0, 0, 1];
    }

    public double[] Inverse(double[] m, double[] seed)
    {
        Guard();
        PantheraRobot.Validate(m, 16);
        PantheraRobot.Validate(seed);
        Commands++;
        return[m[3], m[7], m[11], 0, 0, 0];
    }

    public double[] InversePosition(double[] p, double[] seed)
    {
        PantheraRobot.Validate(p, 3);
        Validate(seed);
        return[p[0], p[1], p[2], 0, 0, 0];
    }

    public double[] Gravity(double[] p)
    {
        Validate(p);
        return new double[6];
    }

    public double[] Friction(double[] velocity, double[] fc, double[] fv, double threshold)
    {
        Validate(velocity, fc, fv);
        return velocity.Select((x, i) => (Math.Abs(x) < threshold ? 0 : fc[i] * Math.Sign(x)) + fv[i] * x).ToArray();
    }

    public (double[] Lower, double[] Upper) Limits() => ([-2.4, -.1, -.1, -1.6, -1.7, -2.5], [2.4, 3.2, 4, 1.6, 1.7, 2.5]);
    public double[] Jacobian(double[] q)
    {
        Validate(q);
        return Enumerable.Range(0, 36).Select(i => i / 6 == i % 6 ? 1d : 0).ToArray();
    }

    public double Manipulability(double[] q)
    {
        Validate(q);
        return 1;
    }

    public double[] CartesianVelocity(double[] q, double[] twist, double damping)
    {
        Validate(q, twist);
        return twist.ToArray();
    }

    public PlannedTrajectory Plan(double[][] transforms, double[] seed, double duration = 0)
    {
        var points = transforms.Select(t => Inverse(t, seed)).ToArray();
        var times = Enumerable.Range(0, points.Length).Select(i => i * Math.Max(duration, 1) / (points.Length - 1)).ToArray();
        return new(points, points.Select(_ => new double[6]).ToArray(), points.Select(_ => new double[6]).ToArray(), times);
    }

    public void Dispose() => closed = true;
}

internal static class SelfTest
{
    static void Assert(bool condition, string message)
    {
        if (!condition)
            throw new Exception("SELF-TEST: " + message);
    }

    public static void Run()
    {
        Assert(PantheraRobot.AbiVersion == 1, "native ABI");
        double[] start = [0, .1, .2, .3, .4, .5], end = [.3, .5, .7, .9, 1.1, 1.3], vel = Enumerable.Repeat(.1, 6).ToArray();
        foreach (int order in new[]
        {
            5,
            7,
            8
        }

        )
            foreach (double time in new[]
            {
                0d,
                2d
            }

            )
            {
                var s = PantheraRobot.Interpolate(start, end, 2, time, vel, vel, order);
                Assert(s.Position.Zip(time == 0 ? start : end, (a, b) => Math.Abs(a - b)).Max() < 1e-8, "interpolation endpoints");
                Assert(s.Velocity.Max(x => Math.Abs(x - (order == 8 ? .1 : 0))) < 1e-8, "interpolation velocities");
                Assert(s.Acceleration.Max(Math.Abs) < 1e-8, "interpolation acceleration");
            }

        bool rejected = false;
        try
        {
            PantheraRobot.Interpolate(start, end, 0, 0);
        }
        catch (InvalidOperationException)
        {
            rejected = true;
        }

        Assert(rejected, "native error propagation");
        string temp = Path.Combine(Path.GetTempPath(), "panthera-csharp-test-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(temp);
        try
        {
            string replay = Path.Combine(temp, "replay.jsonl");
            File.WriteAllLines(replay, new[] { JsonSerializer.Serialize(new Frame(0, start, new double[6], .2, 0)), JsonSerializer.Serialize(new Frame(.05, end, new double[6], 0, 0)) });
            var frames = Trajectory.Load(replay);
            Assert(frames.Count == 2, "trajectory roundtrip");
            string bad = Path.Combine(temp, "bad.jsonl");
            File.WriteAllLines(bad, new[] { File.ReadLines(replay).First(), File.ReadLines(replay).First() });
            rejected = false;
            try
            {
                Trajectory.Load(bad);
            }
            catch (InvalidDataException)
            {
                rejected = true;
            }

            Assert(rejected, "duplicate timestamps");
            var saved = Console.Out;
            using var silent = new StringWriter();
            foreach (string name in Program.Names)
            {
                using var robot = new SimRobot();
                using var leader = new SimRobot();
                // Enough virtual time to finish finite sequences and reach every sustained phase.
                var runner = new Runner(robot, leader, true, 30, CancellationToken.None);
                try
                {
                    Console.SetOut(silent);
                    runner.Run(name, Path.Combine(temp, "record.jsonl"), frames, true);
                }
                catch (OperationCanceledException)
                {
                }
                finally
                {
                    Console.SetOut(saved);
                }

                Assert(Program.ReadOnly(name) || robot.Commands > 0, "commands: " + name);
                if (name == "5_replay_trajectory")
                    Assert(robot.ZeroGripperCommand, "zero-valued gripper replay");
                Console.WriteLine("PASS " + name);
            }

            Assert(Trajectory.Load(Path.Combine(temp, "record.jsonl")).Count > 100, "recorded frames");
            string config = Path.Combine(temp, "invalid.yaml");
            File.WriteAllText(config, "kinematics: {joint_names: []}");
            rejected = false;
            try
            {
                using var robot = new PantheraRobot(config);
            }
            catch (InvalidOperationException)
            {
                rejected = true;
            }

            Assert(rejected, "config rejected before opening hardware");
        }
        finally
        {
            Directory.Delete(temp, true);
        }

        Console.WriteLine("PASS: native ABI/interpolation/errors, JSONL validation, and all registered simulated arm example flows. No hardware was opened.");
    }
}
