param(
    [string]$InputRoot = "E:\PTV3_1_temp_unified_xyz",
    [double]$MaxGroundTiltDeg = 15.0,
    [int]$GroundGridSize = 40,
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path))
)

$ErrorActionPreference = "Stop"
$Exe = Join-Path $ProjectRoot "bin\BodyHeight_GroundPlane.exe"
$LogDir = Join-Path $ProjectRoot "logs"
$Log = Join-Path $LogDir ("body_height_batch_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".log")

if (-not (Test-Path -LiteralPath $Exe)) {
    throw "Executable not found: $Exe. Run scripts\build.ps1 first."
}
if (-not (Test-Path -LiteralPath $InputRoot)) {
    throw "Input root not found: $InputRoot"
}

New-Item -ItemType Directory -Force -Path $LogDir | Out-Null
$env:PATH = "E:\PCL 1.13.0\bin;E:\PCL 1.13.0\3rdParty\Boost\lib;E:\PCL 1.13.0\3rdParty\VTK\bin;E:\PCL 1.13.0\3rdParty\FLANN\bin;E:\PCL 1.13.0\3rdParty\Qhull\bin;E:\PCL 1.13.0\3rdParty\OpenNI2\Redist;" + $env:PATH

& $Exe $InputRoot --batch --max-ground-tilt-deg $MaxGroundTiltDeg --ground-grid-size $GroundGridSize *> $Log
$Code = $LASTEXITCODE
Get-Content $Log -Tail 40
Write-Host "log: $Log"
Write-Host "exit_code=$Code"
exit $Code
