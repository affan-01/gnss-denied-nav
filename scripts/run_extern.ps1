# Launch a Webots extern controller from the project venv.
# Usage (from repo root, with the world already open in Webots):
#   .\scripts\run_extern.ps1                       # runs controllers\m0_hello\m0_hello.py
#   .\scripts\run_extern.ps1 controllers\foo\foo.py
#   .\scripts\run_extern.ps1 controllers\m1_waypoints\m1_waypoints.py -Scenario configs\scenarios\m1_square.yaml
param(
    [string]$Controller = "controllers\m0_hello\m0_hello.py",
    [string]$RobotName = "",
    [string]$Scenario = ""   # scenario YAML for controllers that read GDN_SCENARIO
)

$ErrorActionPreference = "Stop"
$repo = Split-Path -Parent $PSScriptRoot

# Find the Webots install: WEBOTS_HOME first, then common locations.
$homes = @($env:WEBOTS_HOME, "D:\Projects\Webots", "C:\Program Files\Webots") | Where-Object { $_ }
# The launcher moved from mingw64 (<= R2025a) to ucrt64 (newer releases).
$launcher = $null
foreach ($h in $homes) {
    foreach ($sub in @("msys64\ucrt64\bin", "msys64\mingw64\bin")) {
        $candidate = Join-Path $h "$sub\webots-controller.exe"
        if (Test-Path $candidate) { $launcher = $candidate; $env:WEBOTS_HOME = $h; break }
    }
    if ($launcher) { break }
}
if (-not $launcher) {
    throw "webots-controller.exe not found under: $($homes -join ', '). Set WEBOTS_HOME."
}
Write-Host "using $launcher (WEBOTS_HOME=$env:WEBOTS_HOME)"

# Put the venv's python first on PATH so webots-controller picks it up.
$venvScripts = Join-Path $repo ".venv\Scripts"
if (-not (Test-Path $venvScripts)) { throw "No .venv found. Create it first (see README)." }
$env:PATH = "$venvScripts;$env:PATH"

if ($Scenario) { $env:GDN_SCENARIO = (Resolve-Path (Join-Path $repo $Scenario)).Path }

$cliArgs = @()
if ($RobotName) { $cliArgs += "--robot-name=$RobotName" }
$cliArgs += (Join-Path $repo $Controller)

& $launcher @cliArgs
