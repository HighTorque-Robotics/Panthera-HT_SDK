using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_1_forward_kinematics_test
{
    public static int Main(string[] args) => Program.RunExample("1_forward_kinematics_test", args);
    internal static string Values(IEnumerable<double> values) => "[" + string.Join(", ", values.Select(x => x.ToString("F4", System.Globalization.CultureInfo.InvariantCulture))) + "]";
    internal static void Matrix(double[] m, int size, string title)
    {
        Console.WriteLine(title + ":");
        for(int i=0;i<size;i++) Console.WriteLine("  " + Values(m.Skip(i*size).Take(size)));
    }
    internal static double[] Rotation(double[] m) => [m[0],m[1],m[2],m[4],m[5],m[6],m[8],m[9],m[10]];
    internal static double[] EulerDegrees(double[] m)
    {
        double sy=Math.Sqrt(m[0]*m[0]+m[4]*m[4]);
        bool singular=sy<1e-6;
        return new[]{Math.Atan2(singular ? -m[6] : m[9], singular ? m[5] : m[10]),
            Math.Atan2(-m[8],sy), singular ? 0 : Math.Atan2(m[4],m[0])}.Select(x=>x*180/Math.PI).ToArray();
    }
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        Console.WriteLine("正运动学测试：每 1 s 显示一次，Ctrl+C 退出；仅查询和计算，不发送运动目标。");
        while(true)
        {
            context.Check();
            var q=context.Robot.ReadState().Positions;
            var m=context.Robot.Forward(q);
            Console.WriteLine("\n"+new string('=',60)+"\n机械臂正运动学结果\n"+new string('=',60));
            Console.WriteLine("关节角度 (rad): " + Values(q));
            Console.WriteLine("关节角度 (deg): " + Values(q.Select(x=>x*180/Math.PI)));
            Console.WriteLine("末端位置 (m): " + Values([m[3],m[7],m[11]]));
            Matrix(Rotation(m),3,"旋转矩阵 (R)");
            var e=EulerDegrees(m);
            Console.WriteLine($"欧拉角 (deg, ZYX / RPY): Roll={e[0]:F2}, Pitch={e[1]:F2}, Yaw={e[2]:F2}");
            Matrix(m,4,"4x4变换矩阵 (T)");
            context.Wait(1);
        }
    }
}
