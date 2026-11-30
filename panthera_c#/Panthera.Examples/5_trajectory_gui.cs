// C# entry point and local HTTP host; the SDK owns the trajectory/control worker.
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_5_trajectory_gui
{
    public static int Main(string[] args) => ComArguments.Run(args, "5_trajectory_gui", RunCore);
    static int RunCore(string[] args)
    {
        try
        {
            var options = new Dictionary<string, string>();
            for (int i = 0; i < args.Length; i++)
            {
                string k = args[i];
                if (k is "--simulate" or "--execute")
                    options.Add(k, "true");
                else if (k is "--config" or "--dir" or "--seconds")
                {
                    if (++i >= args.Length)
                        throw new ArgumentException("Missing " + k);
                    options.Add(k, args[i]);
                }
                else
                    throw new ArgumentException("Unknown option " + k);
            }

            bool simulated = options.ContainsKey("--simulate");
            double seconds = options.TryGetValue("--seconds", out var sec) ? double.Parse(sec, System.Globalization.CultureInfo.InvariantCulture) : 0;
            if (sec != null && (!double.IsFinite(seconds) || seconds <= 0))
                throw new ArgumentException("Invalid seconds");
            string config = options.GetValueOrDefault("--config", Path.Combine(AppContext.BaseDirectory, "robot_param", "Follower.yaml"));
            string html = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "trajectory_studio.html"));
            using var studio = new TrajectoryStudio(config, options.GetValueOrDefault("--dir", "trajectory"), simulated, options.ContainsKey("--execute"));
            using var cancel = new CancellationTokenSource();
            ConsoleCancelEventHandler handler = (_, e) =>
            {
                e.Cancel = true;
                cancel.Cancel();
            };
            Console.CancelKeyPress += handler;
            var listener = new TcpListener(IPAddress.Loopback, 0);
            listener.Start();
            string token = Convert.ToHexString(System.Security.Cryptography.RandomNumberGenerator.GetBytes(32));
            Console.WriteLine($"{(simulated ? "SIMULATION" : "HARDWARE")} GUI: http://127.0.0.1:{((IPEndPoint)listener.LocalEndpoint).Port}/?token={token}");
            var clock = System.Diagnostics.Stopwatch.StartNew();
            try
            {
                while (!cancel.IsCancellationRequested && (seconds == 0 || clock.Elapsed.TotalSeconds < seconds))
                {
                    if (!listener.Pending())
                    {
                        cancel.Token.WaitHandle.WaitOne(50);
                        continue;
                    }

                    using var client = listener.AcceptTcpClient();
                    client.ReceiveTimeout = 1500;
                    client.SendTimeout = 1500;
                    using var stream = client.GetStream();
                    string response, status = "200 OK", type = "application/json; charset=utf-8";
                    try
                    {
                        var bytes = new List<byte>();
                        while (bytes.Count < 32768)
                        {
                            int b = stream.ReadByte();
                            if (b < 0)
                                throw new IOException("Incomplete request");
                            bytes.Add((byte)b);
                            if (bytes.Count >= 4 && bytes.TakeLast(4).SequenceEqual(new byte[] { 13, 10, 13, 10 }))
                                break;
                        }

                        if (bytes.Count >= 32768)
                            throw new IOException("Headers too large");
                        var lines = Encoding.ASCII.GetString(bytes.ToArray()).Split("\r\n");
                        var first = lines[0].Split(' ');
                        if (first.Length != 3)
                            throw new IOException("Invalid request");
                        var headers = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
                        foreach (var line in lines.Skip(1))
                        {
                            int colon = line.IndexOf(':');
                            if (colon > 0)
                                headers.Add(line[..colon], line[(colon + 1)..].Trim());
                        }

                        if (first[0] == "GET" && first[1] == "/?token=" + token)
                        {
                            response = html;
                            type = "text/html; charset=utf-8";
                        }
                        else if (first[0] == "POST" && first[1] == "/api" && headers.GetValueOrDefault("X-Panthera-Token") == token)
                        {
                            int length = int.Parse(headers.GetValueOrDefault("Content-Length", "0"));
                            if (length < 0 || length > 1024 * 1024)
                                throw new IOException("Request too large");
                            var body = new byte[length];
                            stream.ReadExactly(body);
                            response = studio.Request(Encoding.UTF8.GetString(body));
                        }
                        else
                        {
                            status = "403 Forbidden";
                            response = JsonSerializer.Serialize(new { error = "Use the URL printed by the launcher" });
                        }
                    }
                    catch (Exception e)
                    {
                        status = "400 Bad Request";
                        response = JsonSerializer.Serialize(new { error = e.Message });
                    }

                    var payload = Encoding.UTF8.GetBytes(response);
                    var head = Encoding.ASCII.GetBytes($"HTTP/1.1 {status}\r\nContent-Type: {type}\r\nContent-Length: {payload.Length}\r\nConnection: close\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n\r\n");
                    try
                    {
                        stream.Write(head);
                        stream.Write(payload);
                    }
                    catch (IOException)
                    {
                    }
                }
            }
            finally
            {
                listener.Stop();
                Console.CancelKeyPress -= handler;
                studio.Request("{\"command\":\"stop\"}");
            }

            return 0;
        }
        catch (Exception e)
        {
            Console.Error.WriteLine(e.Message);
            return 1;
        }
    }
}
