param(
    [string]$PclRoot = "E:\PCL 1.13.0"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path -LiteralPath $PclRoot)) {
    throw "PCL root not found: $PclRoot"
}

$Paths = @(
    "$PclRoot\bin",
    "$PclRoot\3rdParty\Boost\lib",
    "$PclRoot\3rdParty\VTK\bin",
    "$PclRoot\3rdParty\FLANN\bin",
    "$PclRoot\3rdParty\Qhull\bin",
    "$PclRoot\3rdParty\OpenNI2\Redist"
)

$env:PATH = ($Paths -join ";") + ";" + $env:PATH
Write-Host "PCL runtime PATH configured: $PclRoot"
