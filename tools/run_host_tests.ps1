# Builds and runs every host unit-test suite (components/*/test) with MSVC.
# Usage (from any directory):  powershell -File tools/run_host_tests.ps1
$ErrorActionPreference = "Stop"
$project = Split-Path -Parent $PSScriptRoot

# Import the MSVC x64 developer environment into this process.
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw "MSVC Build Tools not found" }
$vcvars = Join-Path $vs "VC\Auxiliary\Build\vcvars64.bat"
cmd /c "`"$vcvars`" >nul && set" | ForEach-Object {
    if ($_ -match "^([^=]+)=(.*)$") { [Environment]::SetEnvironmentVariable($matches[1], $matches[2], "Process") }
}

# Prefer the CMake/Ninja shipped with ESP-IDF tools when available.
$tools = if ($env:IDF_TOOLS_PATH) { $env:IDF_TOOLS_PATH } else { "C:\Espressif" }
foreach ($pattern in @("$tools\tools\cmake\*\bin", "$tools\tools\ninja\*")) {
    $dir = Get-ChildItem $pattern -Directory -ErrorAction SilentlyContinue | Select-Object -Last 1
    if ($dir) { $env:Path = "$($dir.FullName);$env:Path" }
}

$failed = @()
Get-ChildItem "$project\components\*\test\CMakeLists.txt" | ForEach-Object {
    $suite = $_.Directory.Parent.Name
    $build = Join-Path $project "build-test\$suite"
    Write-Host "== $suite"
    cmake -S $_.Directory.FullName -B $build -G Ninja -DCMAKE_BUILD_TYPE=Debug | Out-Null
    if ($LASTEXITCODE -ne 0) { $failed += $suite; return }
    cmake --build $build
    if ($LASTEXITCODE -ne 0) { $failed += $suite; return }
    ctest --test-dir $build --output-on-failure
    if ($LASTEXITCODE -ne 0) { $failed += $suite }
}
if ($failed.Count -gt 0) { Write-Host "FAILED: $($failed -join ', ')"; exit 1 }
Write-Host "All host test suites passed"
