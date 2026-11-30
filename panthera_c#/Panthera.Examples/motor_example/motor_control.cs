namespace Panthera.Examples;
internal static class Example_motor_motor_control
{
    public static int Main(string[] args) => ComArguments.Run(args, "motor_motor_control", RunCore);
    static int RunCore(string[] args)
    {
        Console.WriteLine("1 Basic; 2 Multi-motor; 3 Sine; 4 Advanced; 5 Information; 6 Timeout; 0 All");
        int choice = args.Contains("--simulate") ? 0 : int.Parse(Console.ReadLine() ?? "5");
        if (choice < 0 || choice > 6)
            return 1;
        return MotorContext.Run(args, c =>
        {
            foreach (int n in choice == 0 ? Enumerable.Range(1, 6) : new[]
            {
                choice
            }

            )
                Run(c, n);
        }, choice == 5);
    }

    static void Run(MotorContext c, int selection)
    {
        switch (selection)
        {
            case 1:
                foreach (double p in new[]
                {
                    .5,
                    -.5,
                    0
                }

                )
                {
                    c.Position(0, p);
                    c.Send();
                    c.Wait(1);
                    c.Show();
                }

                break;
            case 2:
                if (c.Count < 2)
                {
                    Console.WriteLine("Requires at least 2 motors");
                    break;
                }

                for (int i = 0; i < c.Count; i++)
                    c.Position(i, i % 2 == 0 ? .5 : -.5);
                c.Send();
                c.Wait(2);
                c.Show();
                break;
            case 3:
                double start = c.Now;
                while (c.Now - start < 5)
                {
                    c.Check();
                    c.Position(0, Math.Sin(Math.PI * (c.Now - start)));
                    c.Send();
                    c.Wait(.001);
                }

                break;
            case 4:
                foreach (var(p, v, limit)in new[]
                {
                    (1d, .5, 10d),
                    (-1d, .5, 10d),
                    (0d, .2, 5d)
                }

                )
                {
                    c.PositionVelocity(0, p, v, limit);
                    c.Send();
                    c.Wait(2);
                }

                c.Mit(0, .5, .1, 0, 50, 5);
                c.Send();
                c.Wait(2);
                break;
            case 5:
                c.Information();
                c.Show();
                break;
            case 6:
                c.SetTimeout(100);
                c.Position(0, 1);
                c.Send();
                c.Wait(1);
                c.Stop();
                break;
        }
    }
}
