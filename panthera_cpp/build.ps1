param([string]$EnvironmentPath='C:\panthera-env',[switch]$Fresh)
$ErrorActionPreference='Stop'
try {
    $env:CONDA_PREFIX=$EnvironmentPath
    & "$PSScriptRoot\..\scripts\build-migrated-examples.ps1" -EnvironmentPath $EnvironmentPath -Fresh:$Fresh
    if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
    & "$EnvironmentPath\python.exe" "$PSScriptRoot\package_windows.py"
    exit $LASTEXITCODE
} catch { Write-Host $_ -ForegroundColor Red; exit 1 }
