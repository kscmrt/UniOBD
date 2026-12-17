# ESP-IDF refuses project paths with spaces ("Elm327 test").
# Mirror the sources to a space-free folder and build there.
# Usage:  .\build.ps1            build
#         .\build.ps1 upload     build and flash over USB
param([string]$Target = "")

$src = $PSScriptRoot
$dst = Join-Path $env:USERPROFILE "obd-fw-build"
$py = Join-Path $env:LOCALAPPDATA "Programs\Python\Python312\python.exe"

robocopy $src $dst /MIR /XD .pio build-host .vscode /XF build.ps1 /NFL /NDL /NJH /NJS /NP | Out-Null
if ($LASTEXITCODE -ge 8) { throw "robocopy failed ($LASTEXITCODE)" }

$pioArgs = @("-m", "platformio", "run", "-d", $dst, "-e", "esp32")
if ($Target) { $pioArgs += @("-t", $Target) }
& $py @pioArgs
exit $LASTEXITCODE
