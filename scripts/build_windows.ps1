param(
    [ValidateSet("Debug", "Release")]
    [string]$Configuration = "Release",
    [switch]$SkipRobot,
    [switch]$SkipPython
)

$ErrorActionPreference = "Stop"

function Invoke-Checked {
    param([scriptblock]$Command)
    & $Command
    if ($LASTEXITCODE -ne 0) {
        throw "Command failed with exit code ${LASTEXITCODE}: $Command"
    }
}

if (-not $env:CONDA_PREFIX) {
    throw "Activate the Windows Conda environment described in WINDOWS.md first."
}
if (-not (Get-Command cl.exe -ErrorAction SilentlyContinue)) {
    throw "MSVC was not found. Run this script from an x64 Native Tools prompt for Visual Studio 2022."
}
if ($SkipRobot -and -not $SkipPython) {
    Write-Host "Skipping the Python wheel because it links to the robot SDK."
    $SkipPython = $true
}

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$BuildRoot = Join-Path $RepoRoot "build\windows"
$MotorBuild = Join-Path $BuildRoot "motor"
$RobotBuild = Join-Path $BuildRoot "robot"
$ConsumerBuild = Join-Path $BuildRoot "consumer"
$InstallPrefix = Join-Path $BuildRoot "install"
$WheelDirectory = Join-Path $BuildRoot "wheelhouse"
$RuntimeConfig = Join-Path $BuildRoot "robot_param"
$RuntimeUrdf = Join-Path $BuildRoot "Panthera-HT_description\urdf"

$CondaLibrary = Join-Path $env:CONDA_PREFIX "Library"
$env:CMAKE_PREFIX_PATH = "$InstallPrefix;$env:CONDA_PREFIX;$CondaLibrary"
$env:GLIB_PATH = $CondaLibrary
$env:CMAKE_GENERATOR = "Ninja"
$env:CL = "/utf-8 /bigobj $env:CL"
$env:VSLANG = "1033"

Invoke-Checked {
    cmake -S (Join-Path $RepoRoot "panthera_cpp\motor_cpp") `
          -B $MotorBuild -G Ninja `
          "-DCMAKE_BUILD_TYPE=$Configuration" `
          "-DCMAKE_INSTALL_PREFIX=$InstallPrefix" `
          -DHIGHTORQUE_BUILD_EXAMPLES=ON `
          -DHIGHTORQUE_BUILD_TESTS=ON
}
Invoke-Checked { cmake --build $MotorBuild --config $Configuration --parallel }
Invoke-Checked { ctest --test-dir $MotorBuild -C $Configuration --output-on-failure }
Invoke-Checked { cmake --install $MotorBuild --config $Configuration }

# The upstream examples resolve ../robot_param from their working directory.
# Mirror source configurations beside the Windows build folders so the
# examples can be launched directly from $MotorBuild or $RobotBuild.
New-Item -ItemType Directory -Force -Path $RuntimeConfig | Out-Null
Copy-Item (Join-Path $RepoRoot "panthera_cpp\motor_cpp\robot_param\*") `
    -Destination $RuntimeConfig -Recurse -Force

if (-not $SkipRobot) {
    Invoke-Checked {
        cmake -S (Join-Path $RepoRoot "panthera_cpp\robot_cpp") `
              -B $RobotBuild -G Ninja `
              "-DCMAKE_BUILD_TYPE=$Configuration" `
              "-DCMAKE_INSTALL_PREFIX=$InstallPrefix" `
              -DHIGHTORQUE_BUILD_EXAMPLES=OFF `
              -DHIGHTORQUE_BUILD_TESTS=OFF `
              -DPANTHERA_BUILD_EXAMPLES=ON
    }
    Invoke-Checked { cmake --build $RobotBuild --config $Configuration --parallel }
    Invoke-Checked { cmake --install $RobotBuild --config $Configuration }

    Copy-Item (Join-Path $RepoRoot "panthera_cpp\robot_cpp\robot_param\*") `
        -Destination $RuntimeConfig -Recurse -Force
    New-Item -ItemType Directory -Force -Path $RuntimeUrdf | Out-Null
    Copy-Item (Join-Path $RepoRoot "panthera_cpp\robot_cpp\Panthera-HT_description\urdf\*") `
        -Destination $RuntimeUrdf -Recurse -Force

    Invoke-Checked {
        cmake -S (Join-Path $RepoRoot "tests\cmake_consumer") `
              -B $ConsumerBuild -G Ninja `
              "-DCMAKE_BUILD_TYPE=$Configuration" `
              "-DCMAKE_PREFIX_PATH=$InstallPrefix;$env:CONDA_PREFIX;$CondaLibrary"
    }
    Invoke-Checked { cmake --build $ConsumerBuild --config $Configuration --parallel }
    $env:PATH = "$(Join-Path $InstallPrefix 'bin');$env:PATH"
    Invoke-Checked { ctest --test-dir $ConsumerBuild -C $Configuration --output-on-failure }
}

if (-not $SkipPython) {
    New-Item -ItemType Directory -Force -Path $WheelDirectory | Out-Null
    $env:CMAKE_PREFIX_PATH = "$InstallPrefix;$env:CONDA_PREFIX;$CondaLibrary"
    Invoke-Checked {
        python -m pip wheel (Join-Path $RepoRoot "panthera_python") `
            --no-build-isolation --no-deps --wheel-dir $WheelDirectory
    }
}

Write-Host "Windows SDK build completed."
Write-Host "C++ install: $InstallPrefix"
if (-not $SkipPython) {
    Write-Host "Python wheel: $WheelDirectory"
    Write-Host "Run delvewheel repair before distributing the wheel; see WINDOWS.md."
}
