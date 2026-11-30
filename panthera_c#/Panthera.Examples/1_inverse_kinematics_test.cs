using Panthera.SDK;

namespace Panthera.Examples;
internal static class Example_1_inverse_kinematics_test
{
    public static int Main(string[] args) => Program.RunExample("1_inverse_kinematics_test", args);
    internal static void Run(Runner context, string file, List<Frame>? frames, bool forceFeedback)
    {
        Console.WriteLine("逆运动学验证：当前关节 → FK → IK → FK，每 0.5 s 更新，Ctrl+C 退出；不发送运动目标。");
        Console.WriteLine("关节角误差仅表示解的差异；不同关节解也可能对应同一末端位姿。");
        while(true)
        {
            context.Check();
            var q=context.Robot.ReadState().Positions;
            var target=context.Robot.Forward(q);
            var seed=q.Select(x=>x-.1).ToArray();
            Console.WriteLine("\n"+new string('=',60)+"\n机械臂逆运动学验证\n"+new string('=',60));
            Console.WriteLine("当前关节 (rad): " + Example_1_forward_kinematics_test.Values(q));
            Console.WriteLine("逆解初值 (rad): " + Example_1_forward_kinematics_test.Values(seed));
            Console.WriteLine("目标位置 (m): " + Example_1_forward_kinematics_test.Values([target[3],target[7],target[11]]));
            Example_1_forward_kinematics_test.Matrix(Example_1_forward_kinematics_test.Rotation(target),3,"目标旋转矩阵");
            double[]? result=null;
            try { result=context.Robot.Inverse(target,seed); }
            catch(InvalidOperationException ex) { Console.WriteLine("逆解失败："+ex.Message+"；本轮未获得解，下轮重试。"); }
            if(result != null)
            {
                var errors=result.Zip(q,(a,b)=>Math.Abs(a-b)).ToArray();
                var verified=context.Robot.Forward(result);
                var positionError=Math.Sqrt(new[]{3,7,11}.Sum(i=>Math.Pow(verified[i]-target[i],2)));
                var rotationError=Math.Sqrt(new[]{0,1,2,4,5,6,8,9,10}.Sum(i=>Math.Pow(verified[i]-target[i],2)));
                Console.WriteLine("逆解关节 (rad): "+Example_1_forward_kinematics_test.Values(result));
                Console.WriteLine("各关节绝对误差 (rad): "+Example_1_forward_kinematics_test.Values(errors));
                Console.WriteLine($"最大关节误差: {errors.Max():F6} rad");
                Console.WriteLine("验证位置 (m): "+Example_1_forward_kinematics_test.Values([verified[3],verified[7],verified[11]]));
                Console.WriteLine($"末端位置残差: {positionError:F6} m；旋转矩阵残差 (Frobenius): {rotationError:F6}");
            }
            context.Wait(.5);
        }
    }
}
