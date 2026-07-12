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

$SessionTemp = Join-Path $ProjectRoot (".build-tmp-{0}" -f [guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Force $SessionTemp | Out-Null
$env:TEMP = (Resolve-Path $SessionTemp).Path
$env:TMP = $env:TEMP
$env:PIP_CACHE_DIR = Join-Path $SessionTemp "pip-cache"
New-Item -ItemType Directory -Force $env:PIP_CACHE_DIR | Out-Null

& $VenvPython -m pip install --disable-pip-version-check -e ".[dev]"
& $VenvPython -m l20_sim validate --hand both
& $VenvPython -m l20_sim smoke --hand left --frames 120
& $VenvPython -m l20_sim smoke --hand right --frames 120
& $VenvPython -m l20_official validate --hand both
& $VenvPython -m l20_official glove-replay data\glove_sample.jsonl --hand right --frames 3

Write-Host "Official L20 teleop/sensor platform setup and smoke verification completed successfully."
