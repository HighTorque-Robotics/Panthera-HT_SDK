param(
    [Parameter(Mandatory=$true, Position=0)][string]$Example,
    [Parameter(ValueFromRemainingArguments=$true)][string[]]$ExampleArgs
)
$ErrorActionPreference = 'Stop'
$examples = Join-Path $PSScriptRoot 'Panthera.Examples'
$available = Get-ChildItem -LiteralPath $examples -Filter '*.cs' | Where-Object { $_.BaseName -match '^[0-7]_' } | ForEach-Object BaseName
$available += Get-ChildItem -LiteralPath (Join-Path $examples 'motor_example') -Filter '*.cs' | ForEach-Object { 'motor_' + $_.BaseName }
if ($Example -notin $available) { throw "Unknown example: $Example. Available: $($available -join ', ')" }
$repo = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$dotnet = Join-Path $repo '.runtime\dotnet\dotnet.exe'
if (-not (Test-Path -LiteralPath $dotnet)) { $dotnet = (Get-Command dotnet -ErrorAction Stop).Source }
$manifest = Join-Path $repo 'dist\csharp\Panthera-CSharp-Windows-x64\native-files.txt'
if (-not (Test-Path -LiteralPath $manifest)) { throw 'Native runtime is missing. Run panthera_c#\build.ps1 first.' }
if ('--config' -notin $ExampleArgs -and $Example -notlike 'motor_*') {
    $config = Join-Path $repo 'dist\csharp\Panthera-CSharp-Windows-x64\robot_param\Follower.yaml'
    $ExampleArgs = @($ExampleArgs) + @('--config', $config)
}
& $dotnet run --project "$examples\Panthera.Examples.csproj" -c Release "-p:Example=$Example" -- @ExampleArgs
if ($LASTEXITCODE -ne 0) { throw "Example exited with code $LASTEXITCODE" }
