param([string]$EnvironmentPath='C:\panthera-env', [switch]$Fresh, [switch]$MotorExamples)
$ErrorActionPreference='Stop'
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
Import-Module C:\PantheraBuildTools\Common7\Tools\Microsoft.VisualStudio.DevShell.dll
Enter-VsDevShell -VsInstallPath C:\PantheraBuildTools -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
$env:PATH="$EnvironmentPath;$EnvironmentPath\Scripts;$EnvironmentPath\Library\bin;$env:PATH"
$env:CMAKE_PREFIX_PATH="$EnvironmentPath\Library"
$env:GLIB_PATH="$EnvironmentPath\Library"
$env:CL='/utf-8 /bigobj'
$env:VSLANG='1033'
$configureArgs=@()
if($Fresh){$configureArgs+='--fresh'}
if($MotorExamples){
    & cmake @configureArgs -S "$root\panthera_cpp\motor_cpp" -B "$root\build\motor-examples" -G Ninja '-DCMAKE_POLICY_VERSION_MINIMUM=3.5' '-DCMAKE_BUILD_TYPE=Release' '-DHIGHTORQUE_BUILD_EXAMPLES=ON' '-DHIGHTORQUE_BUILD_TESTS=OFF'
    if($LASTEXITCODE -ne 0){throw 'Motor configure failed'}
    & cmake --build "$root\build\motor-examples" --parallel 2
    if($LASTEXITCODE -ne 0){throw 'Motor build failed'}
    return
}
& cmake @configureArgs -S "$root\panthera_c#\native" -B "$root\build\csharp\native" -G Ninja '-DCMAKE_POLICY_VERSION_MINIMUM=3.5' '-DCMAKE_BUILD_TYPE=Release' '-DPANTHERA_BUILD_EXAMPLES=ON' "-DCMAKE_INSTALL_PREFIX=$root\build\csharp\install"
if($LASTEXITCODE -ne 0){throw 'Configure failed'}
& cmake --build "$root\build\csharp\native" --parallel 2
if($LASTEXITCODE -ne 0){throw 'Build failed'}
& cmake --install "$root\build\csharp\native"
if($LASTEXITCODE -ne 0){throw 'Install failed'}
