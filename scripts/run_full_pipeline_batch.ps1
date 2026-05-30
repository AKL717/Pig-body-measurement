param(
    [string]$InputRoot = "E:\PTV3_1_temp_unified_xyz",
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

if (-not (Test-Path -LiteralPath $InputRoot)) {
    throw "Input root not found: $InputRoot"
}

$RunId = Get-Date -Format "yyyyMMdd_HHmmss"
$LogDir = Join-Path $ProjectRoot "logs"
$ManifestPath = Join-Path $LogDir ("full_pipeline_" + $RunId + "_manifest.txt")
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null

if (-not $SkipBuild) {
    Invoke-ProjectScript "build all tools" (Join-Path $ProjectRoot "scripts\build.ps1") @(
        "-ProjectRoot", $ProjectRoot,
        "-MSBuild", $MSBuild
    )
}

if (-not $SkipKeypoints) {
    $Args = @(
        "-InputRoot", $InputRoot,
        "-ProjectRoot", $ProjectRoot,
        "-CandidateCount", "$CandidateCount",
        "-ZExtreme", $ZExtreme
    )
    if ($NoAlign) {
        $Args += "-NoAlign"
    }
    Invoke-ProjectScript "B1-B8 keypoint detection" (Join-Path $ProjectRoot "scripts\run_batch.ps1") $Args
}

if (-not $SkipLength) {
    Invoke-ProjectScript "body length" (Join-Path $ProjectRoot "scripts\run_body_length_batch.ps1") @(
        "-InputRoot", $InputRoot,
        "-ProjectRoot", $ProjectRoot,
        "-Samples", "$LengthSamples"
    )
}

if (-not $SkipWidth) {
    Invoke-ProjectScript "body width" (Join-Path $ProjectRoot "scripts\run_body_width_batch.ps1") @(
        "-InputRoot", $InputRoot,
        "-ProjectRoot", $ProjectRoot,
        "-CurveSamples", "$WidthCurveSamples",
        "-SurfaceLayers", "$WidthSurfaceLayers"
    )
}

if (-not $SkipGirth) {
    Invoke-ProjectScript "body girth" (Join-Path $ProjectRoot "scripts\run_body_girth_batch.ps1") @(
        "-InputRoot", $InputRoot,
        "-ProjectRoot", $ProjectRoot,
        "-SliceThickness", "$GirthSliceThickness",
        "-AngleBins", "$GirthAngleBins",
        "-NurbsControlPoints", "$GirthNurbsControlPoints",
        "-SmoothWindow", "$GirthSmoothWindow",
        "-CurveSamples", "$GirthCurveSamples"
    )
}

if (-not $SkipHeight) {
    Invoke-ProjectScript "body height" (Join-Path $ProjectRoot "scripts\run_body_height_batch.ps1") @(
        "-InputRoot", $InputRoot,
        "-ProjectRoot", $ProjectRoot,
        "-MaxGroundTiltDeg", "$MaxGroundTiltDeg",
        "-GroundGridSize", "$GroundGridSize"
    )
}

$SummaryFiles = @(
    "body_length_measurements_bspline.csv",
    "body_width_measurements.csv",
    "body_girth_measurements.csv",
    "body_height_measurements.csv"
)

@(
    "run_id=$RunId",
    "project_root=$ProjectRoot",
    "input_root=$InputRoot",
    "keypoints_skipped=$SkipKeypoints",
    "length_skipped=$SkipLength",
    "width_skipped=$SkipWidth",
    "girth_skipped=$SkipGirth",
    "height_skipped=$SkipHeight",
    "summary_files:"
) + ($SummaryFiles | ForEach-Object { Join-Path $InputRoot $_ }) | Set-Content -LiteralPath $ManifestPath

Write-Host ""
Write-Host "Full pipeline finished."
Write-Host "Manifest: $ManifestPath"
