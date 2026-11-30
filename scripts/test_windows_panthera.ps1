param([string]$EnvironmentPath='C:\panthera-env',[string]$BuildToolsPath='C:\PantheraBuildTools')
$ErrorActionPreference='Stop'
$repo=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$build=Join-Path $repo 'build\csharp\native'
$install=Join-Path $repo 'build\csharp\install'
Import-Module (Join-Path $BuildToolsPath 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $BuildToolsPath -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
$env:PATH="$install\bin;$EnvironmentPath;$EnvironmentPath\Scripts;$EnvironmentPath\Library\bin;$env:PATH"
$env:CMAKE_PREFIX_PATH="$EnvironmentPath\Library"
$env:GLIB_PATH="$EnvironmentPath\Library"
$env:CL='/utf-8 /bigobj'
function Run([scriptblock]$Command) { & $Command; if ($LASTEXITCODE -ne 0) { throw "Command failed: $Command" } }
Run { cmake -S "$repo\panthera_c#\native" -B $build -G Ninja '-DCMAKE_POLICY_VERSION_MINIMUM=3.5' '-DCMAKE_BUILD_TYPE=Release' '-DPANTHERA_BUILD_TESTS=ON' "-DCMAKE_INSTALL_PREFIX=$install" }
Run { cmake --build $build --parallel 2 }
Run { cmake --install $build }
Run { & "$build\sdk\panthera_math_test.exe" "$repo\panthera_cpp\robot_cpp\robot_param\Follower.yaml" "$repo\panthera_python\robot_param\Follower.yaml" }
