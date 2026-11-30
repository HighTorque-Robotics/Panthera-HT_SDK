using System.Runtime.InteropServices;

namespace Panthera.SDK;

/// <summary>A temporary configuration with COM ports overridden, without editing saved YAML.
/// Keep alive until the robot/studio using ConfigPath has been disposed.</summary>
public sealed class SerialPortConfig : IDisposable
{
    readonly string directory;
    public string ConfigPath { get; }

    [DllImport("panthera_c_api", CallingConvention = CallingConvention.Cdecl)]
    static extern int pt_config_with_com(
        [MarshalAs(UnmanagedType.LPUTF8Str)] string source,
        [MarshalAs(UnmanagedType.LPUTF8Str)] string ports,
        [MarshalAs(UnmanagedType.LPUTF8Str)] string directory);

    public SerialPortConfig(string configPath, string ports)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(configPath);
        ArgumentException.ThrowIfNullOrWhiteSpace(ports);
        directory = Directory.CreateTempSubdirectory("panthera-csharp-com-").FullName;
        ConfigPath = Path.Combine(directory, "config.yaml");
        try { Native.Check(pt_config_with_com(Path.GetFullPath(configPath), ports, directory)); }
        catch { Dispose(); throw; }
    }

    public void Dispose()
    {
        // Only this instance's uniquely created temporary directory is removed.
        try { if (Directory.Exists(directory)) Directory.Delete(directory, recursive: true); }
        catch (IOException) { }
        catch (UnauthorizedAccessException) { }
    }
}
