param(
    [Parameter(Mandatory = $true)]
    [string]$SampleDir,
    [int]$CurveSamples = 160,
    [int]$SurfaceLayers = 80,
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path))
)

$ErrorActionPreference = "Stop"
$Exe = Join-Path $ProjectRoot "bin\BodyWidth_CenterSurface.exe"

if (-not (Test-Path -LiteralPath $Exe)) {
    throw "Executable not found: $Exe. Run scripts\build.ps1 first."
}
if (-not (Test-Path -LiteralPath $SampleDir)) {
    throw "Sample directory not found: $SampleDir"
}

$env:PATH = "E:\PCL 1.13.0\bin;E:\PCL 1.13.0\3rdParty\Boost\lib;E:\PCL 1.13.0\3rdParty\VTK\bin;E:\PCL 1.13.0\3rdParty\FLANN\bin;E:\PCL 1.13.0\3rdParty\Qhull\bin;E:\PCL 1.13.0\3rdParty\OpenNI2\Redist;" + $env:PATH

& $Exe $SampleDir --curve-samples $CurveSamples --surface-layers $SurfaceLayers
exit $LASTEXITCODE
