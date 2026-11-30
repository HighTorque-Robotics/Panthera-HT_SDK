using System.Globalization;
using System.Text;

namespace Panthera.Examples;
internal static class Example_3_sin_trajectory_control_with_plot
{
    public static int Main(string[] args) => Program.RunExample("3_sin_trajectory_control_with_plot", args);
    internal static void Run(Runner c, string file, List<Frame>? frames, bool forceFeedback)
    {
        double[] center = [-.3, 1.1, 1.1, .2, -.3, 0], amplitude = [.4, .4, .4, .5, .4, 0];
        var(lower, upper) = c.Robot.Limits();
        double[] demoLow = [-Math.PI, 0, 0, 0, -Math.PI / 2, -Math.PI], demoHigh = [Math.PI, Math.PI, Math.PI, Math.PI / 2, Math.PI / 2, Math.PI];
        for (int i = 0; i < 6; i++)
        {
            lower[i] = Math.Max(lower[i], demoLow[i]);
            upper[i] = Math.Min(upper[i], demoHigh[i]);
        }

        for (int i = 0; i < 6; i++)
            amplitude[i] = Math.Max(0, Math.Min(amplitude[i], .8 * Math.Min(center[i] - lower[i], upper[i] - center[i])));
        var rows = new List<double[]>();
        try
        {
            CartesianSupport.Move(c, new double[6]);
            CartesianSupport.Move(c, center);
            double start = c.Now, next = start;
            while (c.Now - start < 20)
            {
                c.Check();
                double t = c.Now - start, w = Math.PI;
                var state = c.Robot.ReadState();
                if (state.Joints.Any(j => j.Fault != 0))
                    throw new InvalidOperationException("Motor fault");
                var desired = center.Select((q, i) => q + amplitude[i] * Math.Sin(w * t)).ToArray();
                var velocity = amplitude.Select(a => a * w * Math.Cos(w * t)).ToArray();
                var gravity = c.Robot.Gravity(state.Positions).Select((g, i) => Math.Clamp(g, -CartesianSupport.Torque[i], CartesianSupport.Torque[i])).ToArray();
                c.Robot.Mit(desired, velocity, gravity, CartesianSupport.Kp, CartesianSupport.Kd);
                rows.Add(new[] { t }.Concat(desired).Concat(state.Positions).ToArray());
                next += .002;
                c.Wait(Math.Max(0, next - c.Now));
            }

            CartesianSupport.Move(c, center);
            CartesianSupport.Move(c, new double[6]);
        }
        finally
        {
            if (rows.Count > 0)
                Save(rows, Path.ChangeExtension(file, "svg"));
        }
    }

    internal static void Save(List<double[]> rows, string path)
    {
        string F(double v) => v.ToString("G17", CultureInfo.InvariantCulture);
        using (var csv = new StreamWriter(new FileStream(Path.ChangeExtension(path, "csv"), FileMode.CreateNew)))
        {
            csv.WriteLine("t," + string.Join(',', Enumerable.Range(1, 6).Select(i => "desired" + i)) + "," + string.Join(',', Enumerable.Range(1, 6).Select(i => "actual" + i)));
            foreach (var row in rows)
                csv.WriteLine(string.Join(',', row.Select(F)));
        }

        var svg = new StringBuilder("<svg xmlns='http://www.w3.org/2000/svg' width='1100' height='900' viewBox='0 0 1100 900'><rect width='1100' height='900' fill='white'/><text x='25' y='25'>Joint tracking (rad): blue desired, orange actual; horizontal axis time (s)</text>");
        for (int j = 0; j < 6; j++)
        {
            double low = rows.Min(r => Math.Min(r[j + 1], r[j + 7])) - .05, high = rows.Max(r => Math.Max(r[j + 1], r[j + 7])) + .05;
            double x = 30 + (j % 2) * 550, y = 65 + (j / 2) * 280, width = 480, height = 210, span = Math.Max(.001, rows[^1][0]);
            double rmse = Math.Sqrt(rows.Average(r => Math.Pow(r[j + 1] - r[j + 7], 2)));
            svg.Append($"<text x='{x}' y='{y - 12}'>Joint {j + 1}; RMSE {rmse:F5} rad; range {low:F2}..{high:F2}</text><rect x='{x}' y='{y}' width='{width}' height='{height}' fill='none' stroke='#aaa'/>");
            foreach (int offset in new[]
            {
                1,
                7
            }

            )
            {
                var points = string.Join(' ', rows.Select(r => $"{F(x + width * r[0] / span)},{F(y + height * (high - r[j + offset]) / (high - low))}"));
                svg.Append($"<polyline fill='none' stroke='{(offset == 1 ? "#1769aa" : "#ed7d31")}' stroke-width='1' points='{points}'/>");
            }

            svg.Append($"<text x='{x}' y='{y + height + 18}'>0 s</text><text x='{x + width - 70}' y='{y + height + 18}'>{span:F2} s</text>");
            Console.WriteLine($"Joint {j + 1} RMSE={rmse:F6} rad");
        }

        svg.Append("</svg>");
        using var output = new StreamWriter(new FileStream(path, FileMode.CreateNew));
        output.Write(svg);
        Console.WriteLine("Plot: " + path);
    }
}
