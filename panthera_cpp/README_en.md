# Panthera-HT C++ SDK · Windows

Native C++ SDK for Windows 10/11 x64, providing arm control, kinematics, dynamics and low-level motor interfaces.

## Project Structure

Paths below are relative to `C:\PantheraHT\cpp\panthera_cpp` after installation:

| Path | Purpose |
| --- | --- |
| `robot_cpp\example\` | Arm examples; shared control logic is in headers such as `MigrationSupport.hpp` |
| `robot_cpp\include\panthera\`, `robot_cpp\src\panthera\` | Arm SDK interfaces and implementations |
| `robot_cpp\robot_param\` | Leader/follower YAML and motor parameters |
| `robot_cpp\Panthera-HT_description\` | URDF and model resources |
| `robot_cpp\tests\`, `motor_cpp\tests\` | Arm and low-level software tests |
| `motor_cpp\include\`, `motor_cpp\src\` | Motor, serial and CAN protocol interfaces and implementations |
| `motor_cpp\example\`, `motor_cpp\robot_param\` | Low-level tools and parameters |
| `motor_cpp\msg\`, `motor_cpp\third_part\` | Message definitions and dependency sources |
| `run.cmd`, `run-example.ps1` | Entry points, configuration and argument handling |
| `build.cmd`, `build.ps1`, `package_windows.py` | Build and runtime-file collection for customization; keep these files |

Under the installation root `C:\PantheraHT\cpp`, `scripts` contains shared launch/build scripts, `build` contains build artifacts, and `dist\cpp\Panthera-Cpp-Windows-x64` contains the EXEs, DLLs and runtime resources. `panthera_c#\native` supplies the C ABI bridge required by the build; `native-runtime` is used during C# installation.

Most customization changes `robot_cpp\example`, SDK interfaces or implementations. The installed SDK and downloaded project directory are separate copies; editing the project does not automatically update the installation.

## Installation

Run `packages\Panthera-Cpp-Setup.exe` and follow the wizard. Initial installation needs internet access for missing dependencies; some steps require administrator privileges.

The installer prepares Conda, VS 2022 Build Tools, MSVC and Windows SDK, then builds the examples. The default development directory is `C:\PantheraHT\cpp\panthera_cpp`; build tools default to `C:\PantheraBuildTools`.

## First Run

Connect power, CAN and the USB communication board. Check motor IDs, motor count, CAN channels and gripper settings in the YAML files. In PowerShell, run:

```powershell
cd C:\PantheraHT\cpp\panthera_cpp
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` checks runtime files without opening hardware. Reading actual joint states confirms hardware communication. Press `Ctrl+C` to exit. Only one program may use a serial port at a time. If a desktop shortcut opens CMD, use `dir` to list files.

Motion and calibration examples require `--execute`. Check targets, parameters and surrounding clearance first. `0_robot_set_zero` calibrates the current position as zero; it does not move the arm to zero.

## Common Examples

Run these commands from the installed SDK directory:

```powershell
.\run.cmd --list
.\run.cmd 1_Joint_PosVel_control --execute
.\run.cmd 1_moveJ_control --execute
.\run.cmd 2_gravity_compensation_control --execute
.\run.cmd 5_trajectory_gui --execute
.\run.cmd 5_record_trajectory --execute
.\run.cmd 5_replay_trajectory --execute --file .\motion.jsonl
.\run.cmd motor_01_motor_get_status --com COM7
```

Replace the playback path with your recording. The GUI URL is printed in the terminal; press `Ctrl+C` to stop the background process. Check `single_motor.yaml` before single-motor examples. COM7 is only an example.

Use separate configurations and ports for dual arms, for example:

```powershell
.\run.cmd 5_teleop_control --config .\robot_cpp\robot_param\Follower.yaml --leader .\robot_cpp\robot_param\Leader.yaml --com COM7 --leader-com COM8 --execute
```

`1_Joint_PosVel_control` and `1_moveJ_control` share an arrival tolerance of `0.1 rad` and report joint errors on timeout. Other examples may implement their own waiting logic.

`6_moveL_rotate_control` preflights the entire orientation sequence before opening hardware; any planning failure prevents motion. The cone uses a 15-degree tilt with yaw cancellation instead of a full wrist twist. Run `.\run.cmd 6_moveL_rotate_control --simulate` to check the current model first. Preflight checks model and joint limits, not collisions, hardware tracking or position holding after exit. Normal or abnormal program exit may remove support; use mechanical support and do not interpret `motor brake` as a position lock.

Trajectory timing is based on the continuous spline, without repeated stops at each subdivision. Requested example durations are used when configured velocity and acceleration limits permit; otherwise timing is extended. Limits are not bypassed to match Python.

## Configuration and Models

The current arm interface requires six joints plus a gripper and rejects `gripper_installed: false`. Do not apply this configuration directly to hardware without a gripper.

Paths below are relative to the installed SDK directory:

| Setting or launch method | Default location |
| --- | --- |
| Arm configuration used by `run.cmd` | `robot_cpp\robot_param\Follower.yaml` |
| Motor IDs/count, CAN and serial ports | Referenced file under `robot_cpp\robot_param\motor_param\` |
| Mass, center of mass and inertia | Referenced URDF; default directory: `robot_cpp\Panthera-HT_description\urdf\` |
| Configuration when starting a published EXE directly | `..\dist\cpp\Panthera-Cpp-Windows-x64\robot_param\Follower.yaml` |
| Single-motor configuration | `..\dist\cpp\Panthera-Cpp-Windows-x64\robot_param\single_motor.yaml` |

Use `--config` for another YAML file. If `Serial_Ports` is unset, Windows detection sorts board ports by USB interface `MI_` number. If set, the YAML takes priority. `--com COM7` overrides ports for this run without changing the file. Multiple ports follow `serial_id` order; COM numbers do not indicate CAN channel order. Missing or duplicate interface numbers require explicit port selection.

Exit the program and back up the files before editing the configuration or URDF actually loaded. Save and restart; compilation is unnecessary. In URDF `<inertial>`, `mass` is in kg and center-of-mass `origin xyz` is in m. Reinstallation or runtime updates may overwrite custom models; keep a separate copy.

## Customization

Edit `.cpp` and `.hpp` files under `C:\PantheraHT\cpp\panthera_cpp`, then rebuild without reinstalling. Close running examples first to release EXE/DLL files.

```powershell
cd C:\PantheraHT\cpp\panthera_cpp
conda activate panthera
$EnvPath = $env:CONDA_PREFIX
.\build.cmd -EnvironmentPath $EnvPath
.\run.cmd doctor
```

Alternatively, find the actual environment with `conda env list` and pass its path to `-EnvironmentPath`. Add `-Fresh` for an initial build or to reset CMake configuration. Output goes to `C:\PantheraHT\cpp\dist\cpp\Panthera-Cpp-Windows-x64`, which supplies the EXEs used by `run.cmd`.

Building uses the installed Conda environment and `C:\PantheraBuildTools`. Saved `.ps1` and `.cmd` edits take effect on the next run. If changing the C ABI used by C#, also update the rebuilt native DLLs in the C# runtime directory.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| `run.cmd` not found | Enter `C:\PantheraHT\cpp\panthera_cpp` |
| `--execute` required | Check targets and parameters, then add `--execute` |
| No ports detected | Check the board connection; use `--com` with a verified Device Manager port if needed |
| `Move timeout` | Inspect joint errors, pose, load, torque and motor states; do not simply bypass arrival checks |
| Environment missing or GLib not found | Find the actual environment with `conda env list`; do not assume `C:\panthera-env` |
| `panthera-env.txt` missing | Pass the actual `-EnvironmentPath` when building |
| Missing DLLs or configuration | Keep the complete runtime directory, not just an EXE |
| Configuration edits have no effect | Distinguish `run.cmd` from direct EXE configuration paths; check `--config` |
