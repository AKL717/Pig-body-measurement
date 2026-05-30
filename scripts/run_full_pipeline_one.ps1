param(
    [string]$SampleDir = "E:\PTV3_1_temp_unified_xyz\150",
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)),
    [string]$MSBuild = "E:\Microsoft\VisualStudio\2022\MSBuild\Current\Bin\amd64\MSBuild.exe",
    [switch]$SkipBuild,
    [switch]$SkipKeypoints,
    [switch]$SkipLength,
    [switch]$SkipWidth,
    [switch]$SkipGirth,
    [switch]$SkipHeight,
    [int]$CandidateCount = 10,
    [ValidateSet("max", "min")]
    [string]$ZExtreme = "max",
    [switch]$NoAlign,
    [int]$LengthSamples = 300,
    [int]$WidthCurveSamples = 160,
    [int]$WidthSurfaceLayers = 80,
    [double]$GirthSliceThickness = 0.005,
    [int]$GirthAngleBins = 240,
    [int]$GirthNurbsControlPoints = 64,
    [int]$GirthSmoothWindow = 5,
    [int]$GirthCurveSamples = 720,
    [double]$MaxGroundTiltDeg = 15.0,
    [int]$GroundGridSize = 40
)

$ErrorActionPreference = "Stop"

function Invoke-ProjectScript {
    param(
        [string]$Name,
        [string]$ScriptPath,
        [string[]]$Arguments
    )

    if (-not (Test-Path -LiteralPath $ScriptPath)) {
        throw "Script not found for ${Name}: $ScriptPath"
    }

    Write-Host ""
    Write-Host "===== $Name ====="
    & powershell.exe -NoProfile -ExecutionPolicy Bypass -File $ScriptPath @Arguments
    $Code = $LASTEXITCODE
    if ($Code -ne 0) {
        throw "${Name} failed with exit code $Code"
    }
}

if (-not (Test-Path -LiteralPath $SampleDir)) {
    throw "Sample dir not found: $SampleDir"
}

if (-not $SkipBuild) {
    Invoke-ProjectScript "build all tools" (Join-Path $ProjectRoot "scripts\build.ps1") @(
        "-ProjectRoot", $ProjectRoot,
        "-MSBuild", $MSBuild
    )
}

if (-not $SkipKeypoints) {
    $Args = @(
        "-SampleDir", $SampleDir,
        "-ProjectRoot", $ProjectRoot,
        "-CandidateCount", "$CandidateCount",
        "-ZExtreme", $ZExtreme
    )
    if ($NoAlign) {
        $Args += "-NoAlign"
    }
    Invoke-ProjectScript "B1-B8 keypoint detection" (Join-Path $ProjectRoot "scripts\run_one.ps1") $Args
}

if (-not $SkipLength) {
    Invoke-ProjectScript "body length" (Join-Path $ProjectRoot "scripts\run_body_length_one.ps1") @(
        "-SampleDir", $SampleDir,
        "-ProjectRoot", $ProjectRoot,
        "-Samples", "$LengthSamples"
    )
}

if (-not $SkipWidth) {
    Invoke-ProjectScript "body width" (Join-Path $ProjectRoot "scripts\run_body_width_one.ps1") @(
        "-SampleDir", $SampleDir,
        "-ProjectRoot", $ProjectRoot,
        "-CurveSamples", "$WidthCurveSamples",
        "-SurfaceLayers", "$WidthSurfaceLayers"
    )
}

if (-not $SkipGirth) {
    Invoke-ProjectScript "body girth" (Join-Path $ProjectRoot "scripts\run_body_girth_one.ps1") @(
        "-SampleDir", $SampleDir,
        "-ProjectRoot", $ProjectRoot,
        "-SliceThickness", "$GirthSliceThickness",
        "-AngleBins", "$GirthAngleBins",
        "-NurbsControlPoints", "$GirthNurbsControlPoints",
        "-SmoothWindow", "$GirthSmoothWindow",
        "-CurveSamples", "$GirthCurveSamples"
    )
}

if (-not $SkipHeight) {
    Invoke-ProjectScript "body height" (Join-Path $ProjectRoot "scripts\run_body_height_one.ps1") @(
        "-SampleDir", $SampleDir,
        "-ProjectRoot", $ProjectRoot,
        "-MaxGroundTiltDeg", "$MaxGroundTiltDeg",
        "-GroundGridSize", "$GroundGridSize"
    )
}

Write-Host ""
Write-Host "Single-sample pipeline finished: $SampleDir"
