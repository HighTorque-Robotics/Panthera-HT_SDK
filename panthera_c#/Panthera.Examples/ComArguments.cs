using System.Text.RegularExpressions;
using Panthera.SDK;

namespace Panthera.Examples;

internal sealed class ComArguments : IDisposable
{
    readonly List<SerialPortConfig> configs = [];
    public string[] Args { get; private set; } = [];
    public bool CheckOnly { get; private set; }

    internal static string Normalize(string value)
    {
        var ports = value.Split(',').Select(p => Regex.IsMatch(p, @"\A[1-9][0-9]*\z") ? "COM" + p : p.ToUpperInvariant()).ToArray();
        if (ports.Any(p => !Regex.IsMatch(p, @"\ACOM[1-9][0-9]*\z")) || ports.Distinct().Count() != ports.Length)
            throw new ArgumentException("Invalid/duplicate COM port; use --com COM5, --com 5 or --com COM5,COM6");
        return string.Join(',', ports);
    }

    public ComArguments(string[] args, string name)
    {
        try
        {
            var remaining = new List<string>();
            string? com = null, leaderCom = null;
            bool dual = name == "5_teleop_control";
            for (int i = 0; i < args.Length; ++i)
            {
                string arg = args[i];
                if (arg is "--com" or "--leader-com")
                {
                    if (arg == "--leader-com" && !dual) throw new ArgumentException("--leader-com is only supported by 5_teleop_control");
                    if (++i >= args.Length) throw new ArgumentException("Missing value: " + arg);
                    var value = Normalize(args[i]);
                    if (arg == "--com") { if (com != null) throw new ArgumentException("Repeated --com"); com = value; }
                    else { if (leaderCom != null) throw new ArgumentException("Repeated --leader-com"); leaderCom = value; }
                }
                else if (arg == "--check-com") CheckOnly = true;
                else if (arg == "--help-com")
                {
                    Console.WriteLine("--com COM5 (or 5, or COM5,COM6); --leader-com COM6 for teleop leader; --check-com checks arguments without hardware. Saved YAML is unchanged.");
                    CheckOnly = true;
                }
                else remaining.Add(arg);
            }
            if (com != null && leaderCom != null && com.Split(',').Intersect(leaderCom.Split(',')).Any())
                throw new ArgumentException("Leader and follower cannot use the same COM port");
            if (CheckOnly)
            {
                Console.WriteLine($"COM: {com?.Replace(',', ' ')}\nLeader COM: {leaderCom?.Replace(',', ' ')}\nPASS: arguments only; no hardware opened");
                Args = remaining.ToArray();
                return;
            }
            string Read(string option, string fallback)
            {
                int index = remaining.IndexOf(option);
                if (index < 0) return fallback;
                if (remaining.LastIndexOf(option) != index || index + 1 >= remaining.Count)
                    throw new ArgumentException("Repeated/missing option: " + option);
                return remaining[index + 1];
            }
            void Set(string option, string path)
            {
                int index = remaining.IndexOf(option);
                if (index < 0) { remaining.Add(option); remaining.Add(path); }
                else remaining[index + 1] = path;
            }
            string source = Read("--config", Path.Combine(AppContext.BaseDirectory, "robot_param", name.StartsWith("motor_") ? "single_motor.yaml" : "Follower.yaml"));
            string master = Read("--leader", Path.Combine(Path.GetDirectoryName(Path.GetFullPath(source))!, "Leader.yaml"));
            bool automatic = com == null && !dual && !remaining.Contains("--simulate") &&
                (Program.ReadOnly(name) || name == "motor_01_motor_get_status" || remaining.Contains("--execute"));
            if (automatic) com = "AUTO";
            if (com != null)
            {
                var config = new SerialPortConfig(source, com); configs.Add(config);
                Set("--config", config.ConfigPath);
                if (!automatic) Console.WriteLine("Robot COM override: " + com);
            }
            if (leaderCom != null)
            {
                var config = new SerialPortConfig(master, leaderCom); configs.Add(config);
                Set("--leader", config.ConfigPath);
                Console.WriteLine("Leader COM override: " + leaderCom);
            }
            else if (dual && com != null) Set("--leader", master);
            Args = remaining.ToArray();
        }
        catch { Dispose(); throw; }
    }

    public void Dispose() { foreach (var config in configs) config.Dispose(); configs.Clear(); }

    public static int Run(string[] args, string name, Func<string[], int> action)
    {
        try { using var options = new ComArguments(args, name); return options.CheckOnly ? 0 : action(options.Args); }
        catch (Exception e) { Console.Error.WriteLine(e.Message); return 1; }
    }
}
