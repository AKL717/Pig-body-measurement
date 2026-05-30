param(
    [string]$InputRoot = "E:\PTV3_1_temp_unified_xyz",
    [double]$SliceThickness = 0.005,
    [int]$AngleBins = 240,
    [int]$NurbsControlPoints = 64,
    [int]$SmoothWindow = 5,
    [int]$CurveSamples = 720,
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path))
)

$ErrorActionPreference = "Stop"
$Exe = Join-Path $ProjectRoot "bin\BodyGirth_Nurbs.exe"
$LogDir = Join-Path $ProjectRoot "logs"
$Log = Join-Path $LogDir ("body_girth_batch_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".log")

if (-not (Test-Path -LiteralPath $Exe)) {
    throw "Executable not found: $Exe. Run scripts\build.ps1 first."
}
if (-not (Test-Path -LiteralPath $InputRoot)) {
    throw "Input root not found: $InputRoot"
}

New-Item -ItemType Directory -Force -Path $LogDir | Out-Null
$env:PATH = "E:\PCL 1.13.0\bin;E:\PCL 1.13.0\3rdParty\Boost\lib;E:\PCL 1.13.0\3rdParty\VTK\bin;E:\PCL 1.13.0\3rdParty\FLANN\bin;E:\PCL 1.13.0\3rdParty\Qhull\bin;E:\PCL 1.13.0\3rdParty\OpenNI2\Redist;" + $env:PATH

& $Exe $InputRoot --batch --slice-thickness $SliceThickness --angle-bins $AngleBins --nurbs-control-points $NurbsControlPoints --smooth-window $SmoothWindow --curve-samples $CurveSamples *> $Log
$Code = $LASTEXITCODE
Get-Content $Log -Tail 40
Write-Host "log: $Log"
Write-Host "exit_code=$Code"
exit $Code
