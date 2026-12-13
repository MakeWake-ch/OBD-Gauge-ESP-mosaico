# Runs the GSP simulator for this app inside the MSVC developer environment.
# Usage:  powershell -File tools/sim.ps1                 (interactive, browser preview)
#         powershell -File tools/sim.ps1 -Headless 8     (bounded smoke run, seconds)
param([int]$Headless = 0)
$ErrorActionPreference = "Stop"
$project = Split-Path -Parent $PSScriptRoot
$workspace = Resolve-Path (Join-Path $project "..\..")

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw "MSVC Build Tools not found" }
cmd /c "`"$vs\VC\Auxiliary\Build\vcvars64.bat`" >nul 2>&1 && set" | ForEach-Object {
    if ($_ -match "^([^=]+)=(.*)$") { [Environment]::SetEnvironmentVariable($matches[1], $matches[2], "Process") }
}
$tools = if ($env:IDF_TOOLS_PATH) { $env:IDF_TOOLS_PATH } else { "C:\Espressif" }
foreach ($pattern in @("$tools\tools\cmake\*\*\bin", "$tools\tools\ninja\*")) {
    $dir = Get-ChildItem $pattern -Directory -ErrorAction SilentlyContinue | Select-Object -Last 1
    if ($dir) { $env:Path = "$($dir.FullName);$env:Path" }
}
$py = Join-Path $env:LOCALAPPDATA "Programs\Python\Python312"
if (Test-Path $py) { $env:Path = "$py;$env:Path" }

Set-Location $workspace
if ($Headless -gt 0) {
    python mosaico.py project sim --project $project --headless --duration $Headless
} else {
    python mosaico.py project sim --project $project --interactive
}
exit $LASTEXITCODE
