using System.Runtime.InteropServices;

namespace Panthera.SDK;
/// <summary>Trajectory file/recipe management and cancellable recording/playback service.</summary>
public sealed class TrajectoryStudio : IDisposable
{
    const string Dll = "panthera_c_api";
    readonly object gate = new();
    ulong handle;
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    static extern int pt_studio_open([MarshalAs(UnmanagedType.LPUTF8Str)] string config, [MarshalAs(UnmanagedType.LPUTF8Str)] string directory, int simulate, int execute, out ulong h);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    static extern int pt_studio_request(ulong h, [MarshalAs(UnmanagedType.LPUTF8Str)] string request, out IntPtr response);
    [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
    static extern int pt_studio_close(ulong h);
    public TrajectoryStudio(string config, string directory, bool simulate = false, bool execute = false) => Native.Check(pt_studio_open(Path.GetFullPath(config), Path.GetFullPath(directory), simulate ? 1 : 0, execute ? 1 : 0, out handle));
    public string Request(string json)
    {
        lock (gate)
        {
            ObjectDisposedException.ThrowIf(handle == 0, this);
            Native.Check(pt_studio_request(handle, json, out var p));
            return Marshal.PtrToStringUTF8(p)!;
        }
    }

    public void Dispose()
    {
        lock (gate)
        {
            if (handle != 0)
            {
                Native.Check(pt_studio_close(handle));
                handle = 0;
            }
        }

        GC.SuppressFinalize(this);
    }

    ~TrajectoryStudio()
    {
        if (handle != 0)
            pt_studio_close(handle);
    }
}
