param([string]$EnvironmentPath, [switch]$Extras)
$ErrorActionPreference='Stop'
try {
    $root=Split-Path $PSScriptRoot
    $bundle=Join-Path $root 'dist\windows-python\Panthera-Python-Windows-x64-1.0.0'
    if(!$EnvironmentPath){
        & "$bundle\install.ps1"
        $EnvironmentPath=(Get-Content "$bundle\.environment-path" -Raw).Trim()
    }
    $EnvironmentPath=(Resolve-Path -LiteralPath $EnvironmentPath).Path
    $python=Join-Path $EnvironmentPath 'python.exe'
    $env:PATH="$EnvironmentPath;$EnvironmentPath\Scripts;$EnvironmentPath\Library\bin;$env:PATH"
    $env:CONDA_PREFIX=$EnvironmentPath
    $env:PYTHONUTF8='1'
    if($Extras){
        & $python -m pip install PyQt5 matplotlib pynput feetech-servo-sdk websockets
        if($LASTEXITCODE -ne 0){throw 'Optional dependency installation failed.'}
    }
    & $python -m pip check
    if($LASTEXITCODE -ne 0){throw 'Environment dependencies conflict.'}
    Push-Location "$PSScriptRoot\scripts"
    try { & $python -B -m Panthera_lib doctor } finally { Pop-Location }
    if($LASTEXITCODE -ne 0){throw 'Environment check failed.'}
    [IO.File]::WriteAllText("$PSScriptRoot\.environment-path",$EnvironmentPath)
    Write-Host 'Ready. Edit robot_param YAML, then run: .\run.cmd 0_robot_get_state'
} catch { Write-Host $_ -ForegroundColor Red; exit 1 }
