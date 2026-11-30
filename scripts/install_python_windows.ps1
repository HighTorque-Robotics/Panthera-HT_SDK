$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'activate_windows.ps1')
$wheel = Get-ChildItem "$RepoRoot\build\windows\wheelhouse\*.whl" | Select-Object -First 1
if (-not $wheel) { throw 'Build the SDK wheel first.' }
python -m delvewheel repair $wheel.FullName --add-path "$RepoRoot\build\windows\install\bin;$env:CONDA_PREFIX\Library\bin" -w "$RepoRoot\build\windows\wheelhouse\repaired"
if ($LASTEXITCODE -ne 0) { throw 'Wheel repair failed.' }
$repaired = Get-ChildItem "$RepoRoot\build\windows\wheelhouse\repaired\*.whl" | Select-Object -First 1
python -m pip install --no-deps --force-reinstall $repaired.FullName
if ($LASTEXITCODE -ne 0) { throw 'SDK installation failed.' }
python -m pip install 'osqp>=1.1,<2' PyQt5 pynput
if ($LASTEXITCODE -ne 0) { throw 'Optional dependency installation failed.' }
