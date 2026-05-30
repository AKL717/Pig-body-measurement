param(
    [string]$ProjectRoot = (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)),
    [string]$MSBuild = "E:\Microsoft\VisualStudio\2022\MSBuild\Current\Bin\amd64\MSBuild.exe"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path -LiteralPath $MSBuild)) {
    throw "MSBuild not found: $MSBuild"
}

$Projects = Get-ChildItem -LiteralPath $ProjectRoot -Filter "*.vcxproj" | Sort-Object Name
if ($Projects.Count -eq 0) {
    throw "No .vcxproj files found in $ProjectRoot"
}

foreach ($Project in $Projects) {
    & $MSBuild $Project.FullName /p:Configuration=Release /p:Platform=x64 /m
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
}

Write-Host "Built tools in: $(Join-Path $ProjectRoot 'bin')"
