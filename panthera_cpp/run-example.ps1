param(
    [Parameter(Mandatory=$true,Position=0)][string]$Example,
    [Parameter(ValueFromRemainingArguments=$true)][string[]]$ExampleArgs
)
$ErrorActionPreference='Stop'
if($null -eq $ExampleArgs){$ExampleArgs=@()}
$root=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$exe=Join-Path $root "dist\cpp\Panthera-Cpp-Windows-x64\$Example.exe"
if($Example -notmatch '^[A-Za-z0-9_]+$' -or -not(Test-Path -LiteralPath $exe)){throw 'Unknown or unbuilt example. Run scripts\build-migrated-examples.ps1.'}
$modern=$Example -match '^(motor_|6_|7_|1_Joint_|1_moveJ_control$|2_inv_PosVel_control$|3_sin_trajectory_control_with_plot$|5_trajectory_gui$)'
$readonly=$Example -in @('0_robot_get_state','1_forward_kinematics_test','1_inverse_kinematics_test','motor_01_motor_get_status')
if(!$readonly -and $Example -ne '5_trajectory_gui' -and '--execute' -notin $ExampleArgs -and '--simulate' -notin $ExampleArgs -and '--check-com' -notin $ExampleArgs -and '--help-com' -notin $ExampleArgs){throw 'Control examples require --execute (hardware) or --simulate (offline).'}
$oldPath=$env:PATH
$oldConfig=$env:PANTHERA_EXAMPLE_CONFIG
$oldConsoleInputEncoding=[Console]::InputEncoding
$oldConsoleOutputEncoding=[Console]::OutputEncoding
$oldPipelineEncoding=$OutputEncoding
try {
    # Native executables are compiled with /utf-8. Match both the console code
    # page and PowerShell's native-process decoding, including redirected output.
    $utf8=[System.Text.UTF8Encoding]::new($false)
    [Console]::InputEncoding=$utf8
    [Console]::OutputEncoding=$utf8
    $OutputEncoding=$utf8
    $env:PATH="$root\dist\cpp\Panthera-Cpp-Windows-x64;$root\build\csharp\install\bin;$root\dist\csharp\Panthera-CSharp-Windows-x64;$env:PATH"
    $config=Join-Path $root 'panthera_cpp\robot_cpp\robot_param\Follower.yaml'
    if($modern){
        if('--config' -notin $ExampleArgs -and $Example -like 'motor_*'){$ExampleArgs=@($ExampleArgs)+@('--config',(Join-Path $root 'dist\cpp\Panthera-Cpp-Windows-x64\robot_param\single_motor.yaml'))}
        if('--config' -notin $ExampleArgs -and $Example -notlike 'motor_*'){$ExampleArgs=@($ExampleArgs)+@('--config',$config)}
        & $exe @ExampleArgs
    } else {
        if('--simulate' -in $ExampleArgs){throw 'This legacy C++ example has no simulator. Use the corresponding C# --simulate example.'}
        $positional=@();$leader=$null;$file=$null;$comArgs=@()
        for($i=0;$i -lt $ExampleArgs.Count;$i++){
            $arg=$ExampleArgs[$i]
            if([string]::IsNullOrEmpty($arg)){continue}
            if($arg -eq '--execute'){continue}
            if($arg -in @('--com','--leader-com')){
                if(++$i -ge $ExampleArgs.Count){throw "Missing $arg value"}
                $comArgs+=@($arg,$ExampleArgs[$i]);continue
            }
            if($arg -in @('--check-com','--help-com')){$comArgs+=@($arg);continue}
            if($arg -in @('--config','--file','--leader')){
                if(++$i -ge $ExampleArgs.Count){throw "Missing $arg value"}
                $value=(Resolve-Path -LiteralPath $ExampleArgs[$i]).Path
                switch($arg){'--config'{$config=$value};'--file'{$file=$value};'--leader'{$leader=$value}}
            } else {throw "Unknown option $arg"}
        }
        $env:PANTHERA_EXAMPLE_CONFIG=$config
        if('--check-com' -in $ExampleArgs -or '--help-com' -in $ExampleArgs){}
        elseif($Example -eq '5_replay_trajectory'){if(!$file){throw 'Provide --file recording.jsonl'};$positional=@($file)}
        elseif($Example -eq '5_teleop_control'){if(!$leader -or $leader -eq $config){throw 'Provide a separate --leader YAML with separate COM ports'};$positional=@($leader,$config)}
        & $exe @positional @comArgs
    }
    if($LASTEXITCODE -ne 0){throw "Example exited with code $LASTEXITCODE"}
} finally {
    $env:PATH=$oldPath
    $env:PANTHERA_EXAMPLE_CONFIG=$oldConfig
    [Console]::InputEncoding=$oldConsoleInputEncoding
    [Console]::OutputEncoding=$oldConsoleOutputEncoding
    $OutputEncoding=$oldPipelineEncoding
}
