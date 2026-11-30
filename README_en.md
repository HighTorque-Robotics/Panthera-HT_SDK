# Panthera-HT SDK · Windows

Panthera-HT SDK for Windows 10/11 x64, with Python, C++ and C# interfaces and robot arm examples.

## Installation

Run the required installer from `packages` and follow the wizard. The installer prepares the dependencies and runtime environment.

| SDK | Installer | Default development directory |
| --- | --- | --- |
| Python | `Panthera-Python-Setup.exe` | `C:\PantheraHT\python\panthera_python` |
| C++ | `Panthera-Cpp-Setup.exe` | `C:\PantheraHT\cpp\panthera_cpp` |
| C# | `Panthera-CSharp-Setup.exe` | `C:\PantheraHT\csharp\panthera_c#` |

All three SDKs install under `C:\PantheraHT\` by default. **Install C++ before C#.** When installing all three, use Python → C++ → C#.

Initial installation requires internet access, and some steps require administrator privileges. C++ build tools default to `C:\PantheraBuildTools`. The installers are unsigned, so SmartScreen may report an unknown publisher. See the [installer guide](packages/README_en.md).

## Running Examples

### Connect the communication board

Connect the board to the computer and check **Device Manager → Ports (COM & LPT)**. The supplied seven-channel CAN board should expose **7 COM ports** when connected correctly, as shown below. Other serial devices add more entries.

<p align="center">
  <img src="docs/images/communication-board-com-ports.png" alt="Seven COM ports exposed by the board; example: COM3 through COM9" />
</p>

**The SDKs detect ports automatically; manual selection is usually unnecessary.** On the tested computer, CAN1 maps to COM7. This mapping is not fixed; check it again after changing computers or USB connections. To select a channel manually or work around detection failure, add `--com COM7` in C++/C#.

If reconnecting USB repeatedly does not help, disconnect USB, power-cycle the board, then reconnect USB and check the ports.

### Start an example

Complete the wiring, then run the following in PowerShell:

```powershell
# Python
cd C:\PantheraHT\python\panthera_python
.\run.cmd doctor
# Check robot arm communication
.\run.cmd 0_robot_get_state

# C++
cd C:\PantheraHT\cpp\panthera_cpp
.\run.cmd doctor
.\run.cmd 0_robot_get_state

# C#
cd 'C:\PantheraHT\csharp\panthera_c#'
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` only checks the environment or runtime files. Reading actual joint states confirms hardware communication.
To view more examples, run `.\run.cmd --list` in the corresponding SDK installation directory. Press `Ctrl+C` to exit. If the desktop shortcut opens CMD, use `dir` to list files.

**Note:** Examples starting with `motor_` (under `motor_example` in Python) are **motor examples, not robot arm examples**. They are usually unnecessary for normal use. Reading motor states can help diagnose arm faults; check parameters before using control, calibration or firmware maintenance examples.

### Ports and motion options

- C++: uses YAML `Serial_Ports` when set; otherwise detects ports automatically.
- C#: detects ports for a single arm when `--com` is omitted, without changing the original YAML.
- Python: adapts ports when detection succeeds; otherwise uses the YAML configuration.

COM numbers do not indicate CAN channel order. Configure separate ports for dual arms; only one program may use a port at a time. The order of multiple port arguments corresponds to `serial_id` in the configuration.

C++/C# motion and calibration examples require `--execute`, for example:

```powershell
.\run.cmd 1_Joint_PosVel_control --execute
```

Python motion examples may move immediately on startup. Check the target pose, motor configuration and surrounding clearance first. `0_robot_set_zero` calibrates the current position as zero; it does not move the arm to zero.

## Customization

**Edit, build and run inside the installation directory; reinstallation is unnecessary.** The repository and installation directory are separate copies. Repository edits do not update an installed SDK automatically. Close running examples before building to release EXE/DLL files.

### Python

Edit the `.py` files actually used in the installation directory, save and rerun. No compilation is needed.

### C++

After editing `.cpp` or `.hpp` files, run:

```powershell
cd C:\PantheraHT\cpp\panthera_cpp
conda activate panthera
$EnvPath = $env:CONDA_PREFIX
.\build.cmd -EnvironmentPath $EnvPath
.\run.cmd doctor
```

Use `conda env list` to locate the environment. Add `-Fresh` to regenerate CMake configuration. Runtime files are written to `C:\PantheraHT\cpp\dist\cpp\Panthera-Cpp-Windows-x64`.

### C#

After editing `.cs` files, run the following (.NET 10 SDK required):

```powershell
cd 'C:\PantheraHT\csharp\panthera_c#'
dotnet publish .\Panthera.Examples\Panthera.Examples.csproj -c Release -r win-x64 --self-contained false -o ..\dist\csharp\Panthera-CSharp-Windows-x64
.\run.cmd doctor
```

This reuses the existing native DLLs. After changing C++ or the C ABI, rebuild and update the native DLLs in the C# runtime directory as well.

### Configuration and models

Exit the program and back up the files, then edit the YAML, URDF, `.ps1` or `.cmd` files actually loaded. Save and restart.

- C++ `run.cmd` defaults to `C:\PantheraHT\cpp\panthera_cpp\robot_cpp\robot_param\Follower.yaml`. Starting an EXE directly uses the configuration in its distribution directory.
- C# defaults to `C:\PantheraHT\csharp\dist\csharp\Panthera-CSharp-Windows-x64\robot_param\Follower.yaml`.
- YAML specifies the URDF path. Mass is in kg; center-of-mass position is in m.

See the individual SDK guides for project structure, configuration paths and troubleshooting.

## SDK Guides

- [Python](panthera_python/README_en.md)
- [C++](panthera_cpp/README_en.md)
- [C#](panthera_c%23/README_en.md)

## License

MIT License
