param([string]$EnvironmentPath, [string]$BuildToolsPath='C:\PantheraBuildTools', [switch]$NativeOnly, [switch]$Fresh)
$ErrorActionPreference='Stop'
if (-not $EnvironmentPath) {
    $pointer=Join-Path $PSScriptRoot '..\..\cpp\panthera-env.txt'
    if (Test-Path -LiteralPath $pointer) { $EnvironmentPath=(Get-Content -LiteralPath $pointer -Raw).Trim() }
    elseif ($env:CONDA_PREFIX) { $EnvironmentPath=$env:CONDA_PREFIX }
    else { throw 'Specify -EnvironmentPath with the installed panthera Conda environment path.' }
}
if (-not (Test-Path -LiteralPath (Join-Path $EnvironmentPath 'python.exe'))) {
    throw "Python environment not found: $EnvironmentPath"
}
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$build=Join-Path $root 'build\csharp'
$install=Join-Path $build 'install'
$nativeSource=Join-Path $PSScriptRoot 'native'
$nativePackager=Join-Path $PSScriptRoot 'package_native.py'
if (-not (Test-Path -LiteralPath (Join-Path $root 'panthera_cpp\robot_cpp\CMakeLists.txt'))) {
    # Installed C# sources use the separately installed C++ SDK for native builds.
    $cppRoot=Join-Path $root '..\cpp'
    $nativeSource=Join-Path $cppRoot 'panthera_c#\native'
    $nativePackager=Join-Path $cppRoot 'panthera_c#\package_native.py'
    if (-not (Test-Path -LiteralPath (Join-Path $nativeSource 'CMakeLists.txt'))){
        throw 'Install the C++ SDK beside the C# SDK before building native code.'
    }
}
Import-Module (Join-Path $BuildToolsPath 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $BuildToolsPath -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
$env:PATH="$EnvironmentPath;$EnvironmentPath\Scripts;$EnvironmentPath\Library\bin;$env:PATH"
$env:CMAKE_PREFIX_PATH="$EnvironmentPath\Library"
$env:GLIB_PATH="$EnvironmentPath\Library"
$env:CL='/utf-8 /bigobj'
$env:VSLANG='1033'
function Run([scriptblock]$Command) { & $Command; if ($LASTEXITCODE -ne 0) { throw "Command failed: $Command" } }
$configureArgs=@()
if($Fresh){$configureArgs+='--fresh'}
Run { cmake @configureArgs -S $nativeSource -B "$build\native" -G Ninja '-DCMAKE_POLICY_VERSION_MINIMUM=3.5' '-DCMAKE_BUILD_TYPE=Release' "-DCMAKE_INSTALL_PREFIX=$install" }
Run { cmake --build "$build\native" --parallel 2 }
Run { cmake --install "$build\native" }
if ($NativeOnly) { return }
$dotnet=Join-Path $root '.runtime\dotnet\dotnet.exe'
if (-not (Test-Path $dotnet)) { $dotnet=(Get-Command dotnet -ErrorAction Stop).Source }
$publish=Join-Path $root 'dist\csharp\Panthera-CSharp-Windows-x64'
Run { & $dotnet publish "$PSScriptRoot\Panthera.Examples\Panthera.Examples.csproj" -c Release -r win-x64 --self-contained false -o $publish }
Run { & "$EnvironmentPath\python.exe"  $nativePackager --install $install --dependencies "$EnvironmentPath\Library\bin" --output $publish --preserve-config }
Copy-Item "$PSScriptRoot\README.md" "$publish\README.md" -Force

Run { & "$publish\Panthera.Examples.exe" self-test }

Run { & "$EnvironmentPath\python.exe" "$PSScriptRoot\package_zip.py" $publish }
Write-Host "C# release: $publish"
