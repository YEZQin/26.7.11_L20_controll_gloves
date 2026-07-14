param(
    [string]$Distro = "Ubuntu-22.04"
)

$ErrorActionPreference = "Stop"
$Root = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$Python = Join-Path $Root ".venv\Scripts\python.exe"
if (-not (Test-Path $Python)) {
    throw "Windows virtual environment not found: $Python"
}

$Drive = $Root.Substring(0, 1).ToLowerInvariant()
$Tail = $Root.Substring(3).Replace("\", "/")
$LinuxRoot = "/mnt/$Drive/$Tail"
$DexCommit = "3f56141bc8bd2760d5e452e382937269554ebb21"
$Install = @"
set -euo pipefail
test -x .wsl-camera/bin/python || python3 -m venv .wsl-camera
.wsl-camera/bin/python -m pip install --upgrade pip
.wsl-camera/bin/python -m pip install "git+https://github.com/dexsuite/dex-retargeting.git@$DexCommit" torch==2.13.0 pin==4.1.0 nlopt==2.10.0
PYTHONPATH=src .wsl-camera/bin/python -m l20_official.wsl_retarget_service --validate --hand both
"@

Write-Host "[1/4] Installing pinned WSL dex-retargeting environment"
& wsl.exe -d $Distro --cd $LinuxRoot bash -lc $Install
if ($LASTEXITCODE -ne 0) { throw "WSL camera environment installation failed" }

Write-Host "[2/4] Installing native MediaPipe/OpenCV camera extra"
& $Python -m pip install -e "${Root}[camera]"
if ($LASTEXITCODE -ne 0) { throw "Native camera dependency installation failed" }

Write-Host "[3/4] Downloading and verifying MediaPipe hand model"
& $Python -m l20_official camera-model-install
if ($LASTEXITCODE -ne 0) { throw "MediaPipe model installation failed" }

Write-Host "[4/4] Cross-validating both official L20 hands"
& $Python -m l20_official camera-validate --hand both
if ($LASTEXITCODE -ne 0) { throw "Camera integration validation failed" }

Write-Host "L20 camera teleoperation environment is ready; hardware output remains disabled."
