using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

namespace Panthera.SDK;
public record JointState(double Position, double Velocity, double Torque, int Mode, int Fault);
public record RobotState(JointState[] Joints, JointState Gripper)
{
    public double[] Positions => Joints.Select(s => s.Position).ToArray();
    public double[] Velocities => Joints.Select(s => s.Velocity).ToArray();
    public double[] Torques => Joints.Select(s => s.Torque).ToArray();
}

public record TrajectorySample(double[] Position, double[] Velocity, double[] Acceleration);
public interface IRobot : IDisposable
{
    RobotState ReadState();
    void Stop();
    void SetZero();
    void Position(double[] q, double[] velocity, double[] torqueLimit);
    void Velocity(double[] velocity);
    void Mit(double[] q, double[] velocity, double[] torque, double[] kp, double[] kd);
    void Sync(double[] q, double duration, double[] torqueLimit);
    void Gripper(double position, double velocity, double torqueLimit);
    void GripperMit(double position, double velocity, double torque, double kp, double kd);
    double[] Forward(double[] q);
    double[] Inverse(double[] transform, double[] seed);
    double[] InversePosition(double[] position, double[] seed);
    double[] Jacobian(double[] q);
    double Manipulability(double[] q);
    double[] CartesianVelocity(double[] q, double[] worldTwist, double damping);
    PlannedTrajectory Plan(double[][] transforms, double[] seed, double duration = 0);
    double[] Gravity(double[] q);
    double[] Friction(double[] velocity, double[] fc, double[] fv, double threshold);
    (double[] Lower, double[] Upper) Limits();
}

internal static class Native
{
    const string Dll = "panthera_c_api";
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_abi_version();
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern IntPtr pt_last_error();
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_open([MarshalAs(UnmanagedType.LPUTF8Str)] string config, out ulong handle);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_close(ulong handle);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_state(RobotHandle handle, [Out] double[] output, int capacity);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_control(RobotHandle handle, int kind, double[] input, int length, double scalar);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_math(RobotHandle handle, int kind, double[] input, int length, [Out] double[] output, int capacity);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    internal static extern int pt_interpolate(int order, double[] start, double[] end, double[] v0, double[] v1, int count, double duration, double time, [Out] double[] output, int capacity);
    internal static void Check(int code)
    {
        if (code != 0)
            throw new InvalidOperationException(Marshal.PtrToStringUTF8(pt_last_error()) ?? $"Native error {code}");
    }
}

internal sealed class RobotHandle : SafeHandleZeroOrMinusOneIsInvalid
{
    internal RobotHandle(ulong value) : base(true) => SetHandle((IntPtr)(long)value);
    protected override bool ReleaseHandle() => Native.pt_close((ulong)handle.ToInt64()) == 0;
}

/// <summary>Six-joint C++ Panthera adapter. Paths are UTF-8; matrices are row-major.</summary>
public sealed partial class PantheraRobot : IRobot
{
    readonly RobotHandle handle;
    readonly object gate = new();
    public static int AbiVersion => Native.pt_abi_version();

    public PantheraRobot(string configPath) : this(configPath, false)
    {
    }

    public PantheraRobot(string configPath, bool modelOnly)
    {
        if (AbiVersion != 1)
            throw new NotSupportedException("Unsupported native ABI");
        configPath = Path.GetFullPath(configPath);
        if (!File.Exists(configPath))
            throw new FileNotFoundException("Robot config not found", configPath);
        ulong value;
        Native.Check(modelOnly ? ExtraNative.pt_open_model(configPath, out value) : Native.pt_open(configPath, out value));
        handle = new RobotHandle(value);
    }

    public static double[] Validate(double[] values, int count = 6)
    {
        ArgumentNullException.ThrowIfNull(values);
        if (values.Length != count || values.Any(v => !double.IsFinite(v)))
            throw new ArgumentException($"Expected {count} finite numbers");
        return values;
    }

    static double[] Join(params double[][] arrays) => arrays.SelectMany(ValidateSix).ToArray();
    static double[] ValidateSix(double[] values) => Validate(values);
    void Control(int kind, double[] data, double scalar = 0)
    {
        lock (gate)
        {
            ObjectDisposedException.ThrowIf(handle.IsClosed, this);
            Native.Check(Native.pt_control(handle, kind, data, data.Length, scalar));
        }
    }

    double[] Math(int kind, double[] input, int length)
    {
        var output = new double[length];
        lock (gate)
        {
            ObjectDisposedException.ThrowIf(handle.IsClosed, this);
            Native.Check(Native.pt_math(handle, kind, input, input.Length, output, length));
        }

        return output;
    }

    public RobotState ReadState()
    {
        var data = new double[35];
        lock (gate)
        {
            ObjectDisposedException.ThrowIf(handle.IsClosed, this);
            Native.Check(Native.pt_state(handle, data, data.Length));
        }

        JointState State(int i) => new(data[i * 5], data[i * 5 + 1], data[i * 5 + 2], (int)data[i * 5 + 3], (int)data[i * 5 + 4]);
        return new(Enumerable.Range(0, 6).Select(State).ToArray(), State(6));
    }

    public void Stop() => Control(0, []);
    public void SetZero() => Control(1, []);
    public void Position(double[] q, double[] velocity, double[] torqueLimit) => Control(2, Join(q, velocity, torqueLimit));
    public void Velocity(double[] velocity) => Control(3, Validate(velocity));
    public void Mit(double[] q, double[] velocity, double[] torque, double[] kp, double[] kd) => Control(4, Join(q, velocity, torque, kp, kd));
    public void Sync(double[] q, double duration, double[] torqueLimit)
    {
        if (!double.IsFinite(duration) || duration <= 0)
            throw new ArgumentOutOfRangeException(nameof(duration));
        Control(5, Join(q, torqueLimit), duration);
    }

    public void Gripper(double position, double velocity, double torqueLimit) => Control(6, Validate([position, velocity, torqueLimit], 3));
    public void GripperMit(double position, double velocity, double torque, double kp, double kd) => Control(7, Validate([position, velocity, torque, kp, kd], 5));
    public double[] Forward(double[] q) => Math(0, Validate(q), 16);
    public double[] Inverse(double[] transform, double[] seed) => Math(1, Validate(transform, 16).Concat(Validate(seed)).ToArray(), 6);
    public double[] InversePosition(double[] position, double[] seed) => Math(5, Validate(position, 3).Concat(Validate(seed)).ToArray(), 6);
    public double[] Gravity(double[] q) => Math(2, Validate(q), 6);
    public double[] Friction(double[] velocity, double[] fc, double[] fv, double threshold)
    {
        if (!double.IsFinite(threshold) || threshold <= 0)
            throw new ArgumentOutOfRangeException(nameof(threshold));
        return Math(3, Join(velocity, fc, fv).Append(threshold).ToArray(), 6);
    }

    public (double[] Lower, double[] Upper) Limits()
    {
        var a = Math(4, [], 12);
        return (a[..6], a[6..]);
    }

    public void Dispose()
    {
        lock (gate)
            handle.Dispose();
    }

    public static TrajectorySample Interpolate(double[] start, double[] end, double duration, double time, double[]? startVelocity = null, double[]? endVelocity = null, int order = 7)
    {
        Validate(start);
        Validate(end);
        startVelocity = Validate(startVelocity ?? new double[6]);
        endVelocity = Validate(endVelocity ?? new double[6]);
        var output = new double[18];
        Native.Check(Native.pt_interpolate(order, start, end, startVelocity, endVelocity, 6, duration, time, output, 18));
        return new(output[..6], output[6..12], output[12..]);
    }
}
