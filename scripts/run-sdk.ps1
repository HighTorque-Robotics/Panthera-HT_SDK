param(
    [Parameter(Position=0)][ValidateSet('cpp','csharp','python')][string]$Language,
    [Parameter(Position=1)][string]$Example='--list',
    [Parameter(ValueFromRemainingArguments=$true)][string[]]$ExampleArgs
)
$ErrorActionPreference='Stop'
try {
    $root=Split-Path $PSScriptRoot
    [Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
    $env:PYTHONUTF8='1'
    if($Language -eq 'python') {
        $sdk=Join-Path $root 'panthera_python'
        $scripts=Join-Path $sdk 'scripts'
        $files=@(Get-ChildItem $scripts -Filter '*.py' | Where-Object BaseName -Match '^[0-7]_')
        $files+=@(Get-ChildItem "$scripts\motor_example" -Filter '*.py')
        if($Example -in @('--list','--help')) {
            $files | ForEach-Object { $_.FullName.Substring($scripts.Length+1) }
            Write-Host 'Usage: .\run.cmd 0_robot_get_state | doctor | motor_example\01_motor_get_status'
            Write-Host '7_gamepad_cartesian_vel_control requires Linux evdev; unavailable on Windows.'
            exit 0
        }
        $pointer=Join-Path $sdk '.environment-path'
        if(!(Test-Path $pointer)){throw 'Run .\setup.cmd first. Existing environment: .\setup.cmd -EnvironmentPath C:\panthera-env'}
        $environment=(Get-Content $pointer -Raw).Trim()
        $python=Join-Path $environment 'python.exe'
        if(!(Test-Path $python)){throw 'Python environment missing. Run .\setup.cmd again.'}
        $env:PATH="$environment;$environment\Scripts;$environment\Library\bin;$env:PATH"
        $env:CONDA_PREFIX=$environment
        if($Example -eq 'doctor') {
            Push-Location $scripts
            try { & $python -B -m Panthera_lib doctor } finally { Pop-Location }
        } else {
            $name=$Example -replace '\.py$',''
            if($name -eq '7_gamepad_cartesian_vel_control'){throw 'This example requires Linux evdev and is not supported on Windows.'}
            $file=$files | Where-Object { ($_.FullName.Substring($scripts.Length+1) -replace '\.py$','') -eq ($name -replace '/','\') }
            if(!$file){throw "Unknown example: $Example. Use .\run.cmd --list"}
            # Scripts resolve repository YAML relative to their own source files.
            Push-Location $scripts
            try { & $python -B $file.FullName @ExampleArgs } finally { Pop-Location }
        }
    } elseif($Language -eq 'cpp') {
        $runtime=Join-Path $root 'dist\cpp\Panthera-Cpp-Windows-x64'
        if($Example -in @('--list','--help')) {
            Get-ChildItem $runtime -Filter '*.exe' | Where-Object BaseName -Match '^([0-7]_|motor_)' | ForEach-Object BaseName
            exit 0
        }
        if($Example -eq 'doctor'){ & "$runtime\0_robot_get_state.exe" --portable-check }
        else { & "$root\panthera_cpp\run-example.ps1" $Example @ExampleArgs }
    } else {
        $runtime=Join-Path $root 'dist\csharp\Panthera-CSharp-Windows-x64'
        $exe=Join-Path $runtime 'Panthera.Examples.exe'
        if(!(Test-Path $exe)){throw 'Published runtime missing. Run .\build.cmd -Fresh first.'}
        if($Example -eq 'doctor'){$Example='self-test'}
        if($Example -notin @('--list','--help','self-test','model-test') -and '--config' -notin $ExampleArgs){
            $config=if($Example -like 'motor_*'){'single_motor.yaml'}else{'Follower.yaml'}
            $ExampleArgs=@($ExampleArgs)+@('--config',"$runtime\robot_param\$config")
        }
        & $exe $Example @ExampleArgs
    }
    if($LASTEXITCODE -ne 0){exit $LASTEXITCODE}
} catch { Write-Host $_ -ForegroundColor Red; exit 1 }
