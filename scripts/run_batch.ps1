param(
    [string]$InputRoot = "E:\PTV3_1_temp_unified_xyz",
    [int]$CandidateCount = 10,
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)),
    [switch]$NoAlign,
    [ValidateSet("max", "min")]
    [string]$ZExtreme = "max"
)

$ErrorActionPreference = "Stop"
$Exe = Join-Path $ProjectRoot "bin\BKeypoints_B1_B8.exe"
$LogDir = Join-Path $ProjectRoot "logs"
$Log = Join-Path $LogDir ("run_batch_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".log")

if (-not (Test-Path -LiteralPath $Exe)) {
    throw "Executable not found: $Exe. Run scripts\build.ps1 first."
}
if (-not (Test-Path -LiteralPath $InputRoot)) {
    throw "Input root not found: $InputRoot"
}

New-Item -ItemType Directory -Force -Path $LogDir | Out-Null
$env:PATH = "E:\PCL 1.13.0\bin;E:\PCL 1.13.0\3rdParty\Boost\lib;E:\PCL 1.13.0\3rdParty\VTK\bin;E:\PCL 1.13.0\3rdParty\FLANN\bin;E:\PCL 1.13.0\3rdParty\Qhull\bin;E:\PCL 1.13.0\3rdParty\OpenNI2\Redist;" + $env:PATH

$Args = @($InputRoot, "--batch", "--candidate-count", "$CandidateCount", "--z-extreme", $ZExtreme)
if ($NoAlign) {
    $Args += "--no-align"
}

& $Exe @Args *> $Log
$Code = $LASTEXITCODE
Get-Content $Log -Tail 40
Write-Host "log: $Log"
Write-Host "exit_code=$Code"
exit $Code
