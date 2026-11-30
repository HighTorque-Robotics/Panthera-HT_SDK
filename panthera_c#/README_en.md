# Panthera-HT C# SDK · Windows

C# SDK for Windows 10/11 x64, calling the native C++ implementation through C ABI/P/Invoke, with arm and single-motor examples.

## Project Structure

Paths below are relative to `C:\PantheraHT\csharp\panthera_c#` after installation:

| Path | Purpose |
| --- | --- |
| `Panthera.Examples\` | Example project; edit the corresponding `.cs` to change motion sequences |
| `Panthera.Examples\Program.cs` | Example registration, argument parsing and dispatch |
| `Panthera.Examples\CartesianSupport.cs` | Shared motion and arrival-waiting logic |
| `Panthera.Examples\ComArguments.cs` | Automatic detection and explicit port arguments |
| `Panthera.Examples\motor_example\` | Single-motor examples |
| `Panthera.SDK\` | Robot interfaces, native calls, trajectories and temporary configuration |
| `native\` | C ABI bridge sources; changes require rebuilding native DLLs |
| `run.cmd`, `run-example.ps1` | Unified runtime entry point and source-development helper |
| `build.cmd`, `build.ps1`, `package_native.py`, `package_zip.py` | Full source build and dependency-collection helpers |

Under the installation root `C:\PantheraHT\csharp`, `scripts\run-sdk.ps1` is the shared entry point. `dist\csharp\Panthera-CSharp-Windows-x64` is the actual runtime directory, containing the EXE, managed/native DLLs, `robot_param` and model resources.

Most customization changes `Panthera.Examples` or `Panthera.SDK`, followed by publishing to the runtime directory. The installed SDK and downloaded project directory are separate copies; editing the project does not automatically update the installation.

## Installation

Run the installers in `packages` in this order:

1. `Panthera-Cpp-Setup.exe`
2. `Panthera-CSharp-Setup.exe`

C# requires C++ first. The installer copies native dependencies from `C:\PantheraHT\cpp\native-runtime`, prepares .NET 10 SDK and publishes the examples. The default development directory is `C:\PantheraHT\csharp\panthera_c#`.

Initial installation needs internet access for missing dependencies; some steps require administrator privileges.

## First Run

Connect power, CAN and the USB communication board. Check motor IDs, motor count, CAN channels and gripper settings in the YAML files. In PowerShell, run:

```powershell
cd 'C:\PantheraHT\csharp\panthera_c#'
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` is an offline self-test and does not open hardware. Reading actual joint states confirms hardware communication. Press `Ctrl+C` to exit. Only one program may use a serial port at a time. If a desktop shortcut opens CMD, use `dir` to list files.

Motion and calibration examples require `--execute`. Check targets, parameters and surrounding clearance first. `0_robot_set_zero` calibrates the current position as zero; it does not move the arm to zero.

## Common Examples

Run these commands from the installed SDK directory:

```powershell
.\run.cmd --list
.\run.cmd 1_Joint_PosVel_control --execute
.\run.cmd 1_moveJ_control --execute
.\run.cmd 2_gravity_compensation_control --execute
.\run.cmd 5_trajectory_gui --execute
.\run.cmd 5_record_trajectory --execute --file .\motion.jsonl
.\run.cmd 5_replay_trajectory --execute --file .\motion.jsonl
.\run.cmd motor_01_motor_get_status --com COM7
```

Replace the playback path with your recording. The GUI URL is printed in the terminal; press `Ctrl+C` to stop the background process. Check `single_motor.yaml` before single-motor examples. COM7 is only an example.

Dual-arm operation does not select ports automatically. Use separate configurations and ports, for example:

```powershell
.\run.cmd 5_teleop_control --config ..\dist\csharp\Panthera-CSharp-Windows-x64\robot_param\Follower.yaml --leader ..\dist\csharp\Panthera-CSharp-Windows-x64\robot_param\Leader.yaml --com COM7 --leader-com COM8 --execute
```

`1_Joint_PosVel_control` and `1_moveJ_control` share an arrival tolerance of `0.1 rad` and report joint errors on timeout. Other examples may implement their own waiting logic. Use `.\run.cmd 1_Joint_PosVel_control --simulate --seconds 30` to check the offline command flow; this does not validate real motion or dynamics.

`6_moveL_rotate_control` preflights all 12 segments using the actual model before opening hardware. Failed planning prevents serial connection and motion. The cone uses a 15-degree tilt with yaw cancellation. Run `.\run.cmd 6_moveL_rotate_control --simulate` to check the entire sequence with the current model. Preflight does not check collisions or guarantee hardware tracking or position holding after exit. Normal completion, errors or power loss may remove support; reliable mechanical support is required.

Trajectory timing is based on the continuous spline, without repeated stops at each subdivision. Requested example durations are used when configured velocity and acceleration limits permit; otherwise timing is extended. Limits are not bypassed to match Python.

## Configuration and Models

The current arm interface requires six joints plus a gripper and rejects `gripper_installed: false`. Do not apply this configuration directly to hardware without a gripper.

The default runtime directory is `C:\PantheraHT\csharp\dist\csharp\Panthera-CSharp-Windows-x64`. Paths below are relative to it:

| Setting | File or location |
| --- | --- |
| Leader/follower configuration, gripper and joint limits | `robot_param\Follower.yaml`, `robot_param\Leader.yaml` |
| Motor IDs/count, CAN and serial ports | Referenced file under `robot_param\motor_param\` |
| Mass, center of mass and inertia | Referenced URDF; default directory: `Panthera-HT_description\urdf\` |
| Single-motor parameters | `robot_param\single_motor.yaml` |

Use `--config` for another YAML file and `--leader` for the leader configuration. Single-arm hardware examples without `--com` sort board ports by USB interface `MI_` number and generate a temporary configuration overriding the serial-port list for that run. The original file is unchanged. COM numbers do not indicate CAN channel order.

Use `--com COM7` to select a channel explicitly. Multiple ports, such as `--com COM7,COM8`, follow `serial_id` in the CAN configuration.

Exit the program and back up the files before editing the configuration or URDF actually loaded. Save and restart; C# publishing is unnecessary. The default follower model is `Panthera-HT_description\urdf\Panthera-HT_description_V1.1.0_follower.urdf`. In URDF `<inertial>`, `mass` is in kg and center-of-mass `origin xyz` is in m. Reinstallation or runtime updates may overwrite custom models; keep a separate copy and load it using `--config`.

## Customization

Edit `.cs` files under `C:\PantheraHT\csharp\panthera_c#`, then publish without reinstalling. .NET 10 SDK is required. Close running examples first to release EXE/DLL files.

```powershell
cd 'C:\PantheraHT\csharp\panthera_c#'
dotnet publish .\Panthera.Examples\Panthera.Examples.csproj -c Release -r win-x64 --self-contained false -o ..\dist\csharp\Panthera-CSharp-Windows-x64
.\run.cmd doctor
```

This updates the C# program while reusing existing native DLLs. Saved `.ps1` and `.cmd` edits take effect on the next run.

After changing C++ implementations or the C ABI, build in the C++ installation directory first, then update the corresponding native DLLs in the C# runtime directory. `dotnet publish` alone does not compile C++. When changing native interfaces, also check the C# declarations and ABI compatibility.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| `run.cmd` not found | Enter `C:\PantheraHT\csharp\panthera_c#`, not its parent directory |
| Missing `scripts\run-sdk.ps1` | Check installation completeness; rerun the supplied C# installer |
| `--execute` required | Check targets and parameters, then add `--execute` |
| Automatic detection fails | Check the board connection and native DLLs; use `--com` with a verified port if needed |
| `Move did not reach target` | Inspect joint errors, pose, load, torque and motor states |
| Missing DLLs or ABI errors | Install C++ and use a matching native runtime; keep the complete runtime directory |
| C# edits have no effect | Edit the installed sources and publish to the `dist` runtime directory |
| Configuration edits have no effect | Check the loaded YAML, `--config` and automatic port overrides |
