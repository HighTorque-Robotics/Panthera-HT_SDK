$ErrorActionPreference = 'Stop'
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$CondaRoot = Join-Path $env:USERPROFILE 'miniconda3'
(& (Join-Path $CondaRoot 'Scripts\conda.exe') 'shell.powershell' 'hook') | Out-String | Invoke-Expression
conda activate panthera-win
if ($LASTEXITCODE -ne 0) { throw 'Could not activate panthera-win.' }
$VsWhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
$VsRoot = & $VsWhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $VsRoot) { throw 'Visual Studio C++ Build Tools were not found.' }
Import-Module (Join-Path $VsRoot 'Common7\Tools\Microsoft.VisualStudio.DevShell.dll')
Enter-VsDevShell -VsInstallPath $VsRoot -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
$env:PATH = "$RepoRoot\build\windows\install\bin;$env:CONDA_PREFIX\Library\bin;$env:PATH"
$env:CMAKE_PREFIX_PATH = "$RepoRoot\build\windows\install;$env:CONDA_PREFIX;$env:CONDA_PREFIX\Library"
Write-Host 'Panthera Windows environment ready.'
