using System.Text.Json;
using Panthera.SDK;

namespace Panthera.Examples;
internal sealed record Frame(double t, double[] pos, double[] vel, double? gripper_pos = null, double? gripper_vel = null);
internal static class Trajectory
{
    public static List<Frame> Load(string path)
    {
        var frames = new List<Frame>();
        double last = -1;
        foreach (var line in File.ReadLines(path))
        {
            if (string.IsNullOrWhiteSpace(line))
                continue;
            using var doc = JsonDocument.Parse(line);
            foreach (var key in new[]
            {
                "t",
                "pos",
                "vel"
            }

            )
                if (!doc.RootElement.TryGetProperty(key, out _))
                    throw new InvalidDataException("Missing trajectory field: " + key);
            var f = JsonSerializer.Deserialize<Frame>(line) ?? throw new InvalidDataException("Null trajectory frame");
            PantheraRobot.Validate(f.pos);
            PantheraRobot.Validate(f.vel);
            if (!double.IsFinite(f.t) || f.t < 0 || f.t <= last || (f.gripper_pos.HasValue && !double.IsFinite(f.gripper_pos.Value)) || (f.gripper_vel.HasValue && !double.IsFinite(f.gripper_vel.Value)))
                throw new InvalidDataException("Invalid/non-increasing trajectory timestamp or gripper value");
            frames.Add(f);
            last = f.t;
        }

        if (frames.Count == 0)
            throw new InvalidDataException("Empty trajectory");
        return frames;
    }
}
