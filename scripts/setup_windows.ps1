param(
    [string]$PythonPath = "python"
)

$ErrorActionPreference = "Stop"
$ProjectRoot = Split-Path -Parent $PSScriptRoot
Set-Location $ProjectRoot

if (Test-Path ".venv\Scripts\python.exe") {
    $VenvPython = ".venv\Scripts\python.exe"
    Write-Host "Using existing project environment: $VenvPython"
} else {
    & $PythonPath -c "import sys; assert (3,10) <= sys.version_info[:2] < (3,13), 'Python 3.10-3.12 is required'"
    & $PythonPath -m venv .venv
    $VenvPython = ".venv\Scripts\python.exe"
}

New-Item -ItemType Directory -Force ".build-tmp", ".pip-cache" | Out-Null
$env:TEMP = (Resolve-Path ".build-tmp").Path
$env:TMP = $env:TEMP
$env:PIP_CACHE_DIR = (Resolve-Path ".pip-cache").Path

& $VenvPython -m pip install --disable-pip-version-check -e ".[dev]"
& $VenvPython -m l20_sim validate --hand both
& $VenvPython -m l20_sim smoke --hand left --frames 30
& $VenvPython -m l20_sim smoke --hand right --frames 30

Write-Host "L20 platform setup and smoke verification completed successfully."

