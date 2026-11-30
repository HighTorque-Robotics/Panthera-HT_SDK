using System.Runtime.InteropServices;
using System.Text.Json;

namespace Panthera.SDK;
public sealed record PlannedTrajectory(double[][] Positions, double[][] Velocities, double[][] Accelerations, double[] Timestamps);
internal static class ExtraNative
{
    const string Dll = "panthera_c_api";
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_open_model([MarshalAs(UnmanagedType.LPUTF8Str)] string config, out ulong handle);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_plan(RobotHandle handle, double[] poses, int count, double[] seed, double duration, int smooth, out IntPtr json);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_motor_open([MarshalAs(UnmanagedType.LPUTF8Str)] string config, out ulong handle, out int count);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_motor_close(ulong handle);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_motor_state(ulong handle, [Out] double[] state, int capacity);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_motor_command(ulong handle, int index, int kind, double[] values, int count);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_motor_system(ulong handle, int kind);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_motor_info(ulong handle, out IntPtr json);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_motor_timeout(ulong handle, int milliseconds);
}

public sealed partial class PantheraRobot
{
    public double[] Jacobian(double[] q) => Math(6, Validate(q), 36);
    public double Manipulability(double[] q) => Math(7, Validate(q), 1)[0];
    public double[] CartesianVelocity(double[] q, double[] twist, double damping)
    {
        if (!double.IsFinite(damping) || damping <= 0)
            throw new ArgumentException("Invalid damping");
        return Math(8, Join(q, twist).Append(damping).ToArray(), 6);
    }

    public PlannedTrajectory Plan(double[][] transforms, double[] seed, double duration = 0)
    {
        if (transforms.Length < 2)
            throw new ArgumentException("At least two poses are required");
        var poses = transforms.SelectMany(t => Validate(t, 16)).ToArray();
        Validate(seed);
        lock (gate)
        {
            ObjectDisposedException.ThrowIf(handle.IsClosed, this);
            Native.Check(ExtraNative.pt_plan(handle, poses, transforms.Length, seed, duration, 1, out var pointer));
            return JsonSerializer.Deserialize<PlannedTrajectory>(Marshal.PtrToStringUTF8(pointer)!)!;
        }
    }
}

/// <summary>Low-level motor SDK. Requires an explicit motor configuration; indices are zero based.</summary>
public sealed class MotorRobot : IDisposable
{
    ulong handle;
    readonly object gate = new();
    public int Count { get; }

    public MotorRobot(string config)
    {
        Native.Check(ExtraNative.pt_motor_open(Path.GetFullPath(config), out handle, out int count));
        Count = count;
    }

    public JointState[] ReadState()
    {
        lock (gate)
        {
            Check();
            var data = new double[Count * 5];
            Native.Check(ExtraNative.pt_motor_state(handle, data, data.Length));
            return Enumerable.Range(0, Count).Select(i => new JointState(data[5 * i], data[5 * i + 1], data[5 * i + 2], (int)data[5 * i + 3], (int)data[5 * i + 4])).ToArray();
        }
    }

    void Check() => ObjectDisposedException.ThrowIf(handle == 0, this);
    void Command(int index, int kind, params double[] values)
    {
        if (index < 0 || index >= Count || values.Any(v => !double.IsFinite(v)))
            throw new ArgumentException("Invalid motor command");
        lock (gate)
        {
            Check();
            Native.Check(ExtraNative.pt_motor_command(handle, index, kind, values, values.Length));
        }
    }

    public void Position(int index, double position) => Command(index, 1, position);
    public void Velocity(int index, double velocity) => Command(index, 2, velocity);
    public void Torque(int index, double torque) => Command(index, 3, torque);
    public void Voltage(int index, double voltage) => Command(index, 4, voltage);
    public void Current(int index, double current) => Command(index, 5, current);
    public void PositionVelocity(int index, double position, double velocity, double maxTorque) => Command(index, 6, position, velocity, maxTorque);
    public void Mit(int index, double position, double velocity, double torque, double kp, double kd) => Command(index, 7, position, velocity, torque, kp, kd);
    void System(int kind)
    {
        lock (gate)
        {
            Check();
            Native.Check(ExtraNative.pt_motor_system(handle, kind));
        }
    }

    public void Send() => System(1);
    public void Stop() => System(0);
    public void SetZero() => System(2);
    public void Reset() => System(3);
    public void Brake() => System(4);
    public string Information()
    {
        lock (gate)
        {
            Check();
            Native.Check(ExtraNative.pt_motor_info(handle, out var p));
            return Marshal.PtrToStringUTF8(p)!;
        }
    }

    public void SetTimeout(int milliseconds)
    {
        lock (gate)
        {
            Check();
            Native.Check(ExtraNative.pt_motor_timeout(handle, milliseconds));
        }
    }

    public void Dispose()
    {
        lock (gate)
        {
            if (handle != 0)
            {
                Native.Check(ExtraNative.pt_motor_close(handle));
                handle = 0;
            }
        }

        GC.SuppressFinalize(this);
    }

    ~MotorRobot()
    {
        if (handle != 0)
            ExtraNative.pt_motor_close(handle);
    }
}
