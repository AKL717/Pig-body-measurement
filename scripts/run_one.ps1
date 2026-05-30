param(
    [Parameter(Mandatory = $true)]
    [string]$SampleDir,
    [string]$OutDir = "",
    [int]$CandidateCount = 10,
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)),
    [switch]$NoAlign,
    [ValidateSet("max", "min")]
    [string]$ZExtreme = "max"
)

$ErrorActionPreference = "Stop"
$Exe = Join-Path $ProjectRoot "bin\BKeypoints_B1_B8.exe"

if (-not (Test-Path -LiteralPath $Exe)) {
    throw "Executable not found: $Exe. Run scripts\build.ps1 first."
}
if (-not (Test-Path -LiteralPath $SampleDir)) {
    throw "Sample directory not found: $SampleDir"
}

$env:PATH = "E:\PCL 1.13.0\bin;E:\PCL 1.13.0\3rdParty\Boost\lib;E:\PCL 1.13.0\3rdParty\VTK\bin;E:\PCL 1.13.0\3rdParty\FLANN\bin;E:\PCL 1.13.0\3rdParty\Qhull\bin;E:\PCL 1.13.0\3rdParty\OpenNI2\Redist;" + $env:PATH

$Args = @($SampleDir)
if ($OutDir -ne "") {
    $Args += $OutDir
}
$Args += @("--candidate-count", "$CandidateCount", "--z-extreme", $ZExtreme)
if ($NoAlign) {
    $Args += "--no-align"
}

& $Exe @Args
exit $LASTEXITCODE
