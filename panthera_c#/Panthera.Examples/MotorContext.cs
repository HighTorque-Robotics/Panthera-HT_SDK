using System.Diagnostics;
using Panthera.SDK;

namespace Panthera.Examples;
internal sealed class MotorContext : IDisposable
{
    readonly MotorRobot? hardware;
    readonly Stopwatch clock = Stopwatch.StartNew();
    readonly double seconds;
    double virtualTime;
    readonly CancellationTokenSource cancel = new();
    public int Count => hardware?.Count ?? 2;

    readonly JointState[] fake = [new(0, 0, 0, 0, 0), new(0, 0, 0, 0, 0)];
    public double Now => hardware == null ? virtualTime : clock.Elapsed.TotalSeconds;

    readonly ConsoleCancelEventHandler handler;
    internal MotorContext(string[] args, bool readOnly = false)
    {
        var options = new Dictionary<string, string>();
        for (int i = 0; i < args.Length; i++)
        {
            var k = args[i];
            if (k is "--simulate" or "--execute")
                options.Add(k, "true");
            else if (k is "--config" or "--seconds")
            {
                if (++i >= args.Length)
                    throw new ArgumentException("Missing " + k);
                options.Add(k, args[i]);
            }
            else
                throw new ArgumentException("Unknown option " + k);
        }

        bool simulated = options.ContainsKey("--simulate");
        seconds = options.TryGetValue("--seconds", out var value) ? double.Parse(value, System.Globalization.CultureInfo.InvariantCulture) : simulated ? 1 : double.PositiveInfinity;
        if (seconds <= 0 || double.IsNaN(seconds) || (value != null && !double.IsFinite(seconds)))
            throw new ArgumentException("Invalid seconds");
        if (!simulated)
        {
            if (!readOnly && !options.ContainsKey("--execute"))
                throw new ArgumentException("Add --execute to send motor commands");
            hardware = new MotorRobot(options.GetValueOrDefault("--config") ?? throw new ArgumentException("Provide an explicit low-level motor --config"));
        }

        handler = (_, e) =>
        {
            e.Cancel = true;
            cancel.Cancel();
        };
        Console.CancelKeyPress += handler;
    }

    public void Check()
    {
        if (cancel.IsCancellationRequested || Now >= seconds)
            throw new OperationCanceledException();
    }

    public void Wait(double delay)
    {
        Check();
        if (hardware == null)
            virtualTime += Math.Max(.001, delay);
        else
            cancel.Token.WaitHandle.WaitOne(TimeSpan.FromSeconds(Math.Max(0, Math.Min(delay, seconds - Now))));
        Check();
    }

    public JointState[] ReadState() => hardware?.ReadState() ?? fake.ToArray();
    public void Position(int i, double p)
    {
        if (hardware != null)
            hardware.Position(i, p);
        else
            fake[i] = fake[i] with
            {
                Position = p
            };
    }

    public void Velocity(int i, double v)
    {
        if (hardware != null)
            hardware.Velocity(i, v);
        else
            fake[i] = fake[i] with
            {
                Velocity = v
            };
    }

    public void Torque(int i, double t)
    {
        if (hardware != null)
            hardware.Torque(i, t);
        else
            fake[i] = fake[i] with
            {
                Torque = t
            };
    }

    public void Voltage(int i, double v)
    {
        hardware?.Voltage(i, v);
    }

    public void Current(int i, double v)
    {
        hardware?.Current(i, v);
    }

    public void PositionVelocity(int i, double p, double v, double limit)
    {
        if (hardware != null)
            hardware.PositionVelocity(i, p, v, limit);
        else
        {
            Position(i, p);
            Velocity(i, v);
        }
    }

    public void Mit(int i, double p, double v, double t, double kp, double kd)
    {
        if (hardware != null)
            hardware.Mit(i, p, v, t, kp, kd);
        else
        {
            Position(i, p);
            Velocity(i, v);
            Torque(i, t);
        }
    }

    public void Send() => hardware?.Send();
    public void SetZero()
    {
        hardware?.SetZero();
    }

    public void Reset() => hardware?.Reset();
    public void Stop() => hardware?.Stop();
    public void Show()
    {
        var states = ReadState();
        for (int i = 0; i < Count; i++)
            Console.WriteLine($"Motor {i + 1}: {states[i]}");
    }

    public void Information() => Console.WriteLine(hardware?.Information() ?? "SIMULATED: 2 motors; no firmware information");
    public void SetTimeout(int milliseconds) => hardware?.SetTimeout(milliseconds);
    public void Dispose()
    {
        Console.CancelKeyPress -= handler;
        try
        {
            hardware?.Stop();
        }
        finally
        {
            hardware?.Dispose();
            cancel.Dispose();
        }
    }

    internal static int Run(string[] args, Action<MotorContext> action, bool readOnly = false)
    {
        try
        {
            using var c = new MotorContext(args, readOnly);
            action(c);
            return 0;
        }
        catch (OperationCanceledException)
        {
            Console.WriteLine("Stopped");
            return 0;
        }
        catch (Exception e)
        {
            Console.Error.WriteLine(e.Message);
            return 1;
        }
    }
}
