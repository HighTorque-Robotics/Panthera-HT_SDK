param(
    [string]$EnvironmentPath = 'C:\panthera-env',
    [string]$BuildToolsPath = 'C:\PantheraBuildTools'
)
$ErrorActionPreference = 'Stop'
$repoPath = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$outputPath = Join-Path $repoPath 'build\latency-fix'
$installPath = Join-Path $outputPath 'install'
Import-Module (Join-Path $BuildToolsPath 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $BuildToolsPath -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
$env:PATH = "$EnvironmentPath;$EnvironmentPath\Scripts;$EnvironmentPath\Library\bin;$env:PATH"
$env:CMAKE_PREFIX_PATH = "$installPath;$EnvironmentPath\Library"
$env:GLIB_PATH = "$EnvironmentPath\Library"
$env:CMAKE_GENERATOR = 'Ninja'
$env:CL = '/utf-8 /bigobj'
$env:VSLANG = '1033'

function Invoke-Checked([scriptblock]$Command) {
    & $Command
    if ($LASTEXITCODE -ne 0) { throw "Build command failed: $Command" }
}

Invoke-Checked { cmake -S "$repoPath\panthera_cpp\motor_cpp" -B "$outputPath\motor" -G Ninja '-DCMAKE_POLICY_VERSION_MINIMUM=3.5' '-DCMAKE_BUILD_TYPE=Release' "-DCMAKE_INSTALL_PREFIX=$installPath" '-DHIGHTORQUE_BUILD_EXAMPLES=OFF' '-DHIGHTORQUE_BUILD_TESTS=ON' }
Invoke-Checked { cmake --build "$outputPath\motor" --parallel 4 }
$env:PATH = "$outputPath\motor;$env:PATH"
Invoke-Checked { ctest --test-dir "$outputPath\motor" --output-on-failure }
Invoke-Checked { cmake --install "$outputPath\motor" }

Push-Location "$repoPath\panthera_python"
try {
    Invoke-Checked { python setup.py build --build-base "$outputPath\python" bdist_wheel --bdist-dir "$outputPath\bdist" --dist-dir "$outputPath\wheels" }
} finally {
    Pop-Location
}
$wheel = Get-ChildItem "$outputPath\wheels\*.whl" | Select-Object -First 1
Invoke-Checked { python -m delvewheel repair $wheel.FullName --add-path "$installPath\bin;$EnvironmentPath\Library\bin" -w "$outputPath\repaired" }
Write-Host "Repaired wheel: $outputPath\repaired"
