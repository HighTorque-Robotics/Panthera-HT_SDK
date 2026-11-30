# Panthera-HT Python SDK · Windows

Python 3.10 SDK for Windows 10/11 x64, with robot arm control, kinematics, dynamics and trajectory examples.

## Project Structure

Paths below are relative to `C:\PantheraHT\python\panthera_python` after installation:

| Path | Purpose |
| --- | --- |
| `scripts\` | Arm examples; edit the corresponding `.py` to change motion sequences |
| `scripts\Panthera_lib\` | High-level SDK; `Panthera.py` implements control, model loading and port adaptation |
| `scripts\motor_example\` | Single-motor examples |
| `scripts\tests\` | Software logic tests |
| `robot_param\` | Leader/follower configuration; `motor_param\` holds motor IDs, CAN and serial parameters |
| `Panthera-HT_description_V1.1.0\` | URDF and model resources |
| `motor_whl\` | Python wheels used during installation |
| `hightorque_robot\`, `src\` | Native extension entry point and C++ binding sources |
| `run.cmd` | Entry point calling `scripts\run-sdk.ps1` in the installation root |
| `setup.cmd`, `setup.ps1` | Check and bind the environment; `.environment-path` records its actual location |
| `CMakeLists.txt`, `setup.py`, `pyproject.toml`, `requirements.txt` | Native extension build, Python packaging and dependency configuration |
| `images\` | Documentation images |

Most customization takes place in `scripts` and `robot_param`. The installed SDK and downloaded project directory are separate copies; editing the project does not automatically update the installation.

## Installation

Run `packages\Panthera-Python-Setup.exe` and follow the wizard. Initial installation needs internet access for missing dependencies; some steps require administrator privileges.

The installer prepares Conda, the `panthera` environment and Python dependencies. The default development directory is `C:\PantheraHT\python\panthera_python`. Running Python examples does not require Visual Studio or .NET.

## First Run

Connect power, CAN and the USB communication board. Check motor IDs, motor count, CAN channels and gripper settings in the YAML files. In PowerShell, run:

```powershell
cd C:\PantheraHT\python\panthera_python
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` checks the environment. Reading actual joint states confirms hardware communication. Press `Ctrl+C` to exit. Only one program may use a serial port at a time. If a desktop shortcut opens CMD, use `dir` to list files.

**Python control examples do not require `--execute` and may move immediately on startup.** Check targets, parameters and surrounding clearance first. `0_robot_set_zero` calibrates the current position as zero; it does not move the arm to zero.

## Common Examples

Run these commands from the installed SDK directory:

```powershell
.\run.cmd --list
.\run.cmd 1_Joint_PosVel_control
.\run.cmd 1_moveJ_control
.\run.cmd 2_gravity_compensation_control
.\run.cmd 5_trajectory_gui
.\run.cmd motor_example\01_motor_get_status
```

- Recording/playback: use `5_record_trajectory` and `5_replay_trajectory`. Before playback, set `TRAJECTORY_FILE` in the script to the file under `scripts\trajectory`.
- GUI: requires PyQt5; other interface or plotting examples may require matplotlib.
- Teleoperation: use `5_teleop_control` after checking separate leader/follower configuration and ports.
- GELLO, Quest VR and similar features require the corresponding hardware and extra dependencies; follow each script's instructions.

Use `.\run.cmd --list` for support information. The unified entry point currently does not support the gamepad example.

## Configuration and Models

The default arm configuration is `robot_param\Follower.yaml`. Its `robot.param_file` points to motor parameters, and `urdf.file_path` points to the URDF. An explicit configuration or `PANTHERA_CONFIG` may select a different file; use the path actually loaded.

| Setting | File or location |
| --- | --- |
| Motor IDs/count, CAN and serial ports | File referenced by the YAML under `robot_param\motor_param\` |
| Gripper installation and joint limits | `robot_param\Follower.yaml` |
| Mass, center of mass and inertia | Referenced URDF; default directory: `Panthera-HT_description_V1.1.0\urdf\` |
| Target poses and motion steps | Corresponding example under `scripts\` |

On Windows, successful detection sorts ports by USB interface number and adapts the configuration for that run. If detection fails or finds too few ports, the YAML settings are retained. Check the startup message containing `自适应串口` (adaptive serial ports) to see the selection. COM numbers do not indicate CAN channel order. Python examples have no unified `--com` option.

Exit the program and back up the files before editing configuration or URDF. Save and restart. In URDF `<inertial>`, `mass` is in kg and center-of-mass `origin xyz` is in m. Reinstallation may overwrite custom files; keep a separate copy.

## Customization

Edit the `.py` files actually used under `C:\PantheraHT\python\panthera_python`, save and rerun. No compilation or reinstallation is needed.

`run.cmd` loads high-level code from this SDK's `scripts` directory. Importing from another directory may use packages installed in the Conda environment; check the module's actual path. Editing files in `motor_whl` does not update installed packages automatically. Changes to native extensions or C++ bindings require rebuilding and installing the extension.

To add optional dependencies, activate the environment used by the installation in PowerShell:

```powershell
conda activate panthera
python -m pip install PyQt5 matplotlib pynput feetech-servo-sdk websockets
```

Use the Conda version of Pinocchio prepared by the installer. Do not install another pip package of the same name in that environment.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| `run.cmd` not found | Enter `C:\PantheraHT\python\panthera_python` |
| Environment pointer missing or environment moved | Find the path with `conda env list`, then run `.\setup.cmd -EnvironmentPath <actual-environment-path>` |
| `No module named Panthera_lib` | Prefer `run.cmd`; when running scripts directly, check Python and import paths |
| `DLL load failed` | Check Python 3.10 x64, the Conda environment and native wheel installation |
| Connection failure or waiting for motors | Check power, USB, CAN, motor IDs/count, gripper and port use |
| Configuration edits have no effect | Check the logged configuration path, `config_path`, `PANTHERA_CONFIG` and automatic port overrides |
