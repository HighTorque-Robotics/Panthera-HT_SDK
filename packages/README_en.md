# Panthera-HT SDK Installers

This directory contains separate Python, C++ and C# installers and uninstallers. C# depends on the C++ native SDK: **install C++ before C#.**

## Files

| File | Purpose |
| --- | --- |
| `Panthera-Python-Setup.exe` | Install the Python SDK |
| `Panthera-Python-Uninstall.exe` | Uninstall the Python SDK |
| `Panthera-Cpp-Setup.exe` | Install the C++ SDK, build tools and native runtime |
| `Panthera-Cpp-Uninstall.exe` | Uninstall the C++ SDK |
| `Panthera-CSharp-Setup.exe` | Install the C# SDK; requires C++ first |
| `Panthera-CSharp-Uninstall.exe` | Uninstall the C# SDK |
| `SHA256SUMS.txt` | Installer SHA-256 checksums |

## Installation Order

### Python

Run `Panthera-Python-Setup.exe`. It prepares Python 3.10, a Conda environment, Pinocchio and Windows wheels.

### C++

Run `Panthera-Cpp-Setup.exe`. It prepares VS Build Tools, MSVC, Windows SDK and a Conda environment, then builds the C++ SDK.

### C#

Run these installers in order:

1. `Panthera-Cpp-Setup.exe`
2. `Panthera-CSharp-Setup.exe`

C# calls native DLLs supplied by C++ and cannot be used on its own. When installing all three SDKs, use Python → C++ → C#.

Installation requires internet access, and some steps require administrator privileges. The EXEs are unsigned; Windows SmartScreen may report an unknown publisher.

If terminal output stops scrolling, focus the window and press Enter once to leave text-selection pause mode or acknowledge a continuation prompt. If downloading or compilation is still in progress, wait for that step to finish.

## Dependency Detection

Detection differs by dependency; **some checks use default installation paths**:

| Dependency | Detection or reuse | Notes |
| --- | --- | --- |
| Conda (Miniconda, Miniforge, Anaconda, etc.) | Checks the current environment, PATH, registry, user/system directories and common locations at drive roots | Downloads and installs Miniconda if none is found; not every custom location can be detected |
| Python 3.10 and the `panthera` environment | Queries environments using the detected Conda installation and checks `python.exe` | Reuses an existing environment of that name rather than the default system Python |
| Conda packages (Pinocchio, NumPy, SciPy, PyYAML, CMake, Ninja, pkg-config, GLib, yaml-cpp, pefile, pip, etc.) | Installs or reuses packages in `panthera` | Packages in other environments or system directories do not count |
| Python wheels and runtime packages (OSQP, PyQt5, matplotlib, pynput, feetech-servo-sdk, websockets, etc.) | Checks bundled wheels, installs with that environment's `python -m pip`, then runs `pip check` | Does not check other Python installations for these packages |
| Visual Studio Build Tools, MSVC, Windows SDK | Checks DevShell files in the configured Build Tools directory; default: `C:\PantheraBuildTools\` | A different installation may not be reused; prefer the default path or allow installation |
| .NET 10 SDK | Checks `dotnet` on PATH or `C:\Program Files\dotnet\dotnet.exe` and its SDK version | A custom location outside PATH may not be found; install C++ before C# |
| C++/C# native SDK, DLLs, configuration and shortcuts | Copied, built or created under `C:\PantheraHT\` by the installer | C# requires the C++ native SDK |

Add custom dependency locations to PATH where appropriate. Prefer the listed default locations for Visual Studio Build Tools and .NET. Downloading dependencies requires internet access; some installation steps need administrator privileges.

## Installation Directories and Shortcuts

SDKs default to `C:\PantheraHT\`; C++ build tools default to `C:\PantheraBuildTools\`. Start menu and desktop entries are named:

- `Panthera-HT Python`
- `Panthera-HT C++`
- `Panthera-HT C#`

Single-arm use supports automatic communication-board port detection. C++/C# can override it with `--com`. COM numbers do not indicate CAN channel order. For customization, edit and build inside the SDK's installation directory under `C:\PantheraHT`. See the [main guide](../README_en.md) and individual SDK guides.

## Uninstallation

Run the corresponding `*-Uninstall.exe`. Shared-environment cleanup depends on installation records and use by other components; read the prompts. Miniconda, VS Build Tools and .NET SDK are retained by default. Back up custom code and environments first.

## Check Installer Integrity

Open PowerShell in this directory and run:

```powershell
Get-FileHash .\Panthera-*-Setup.exe -Algorithm SHA256
```

Compare the results with `SHA256SUMS.txt`, which uses uppercase SHA-256 values.
