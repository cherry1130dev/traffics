$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ProjectRoot

function Find-Python {
    $Candidates = @(
        @{ Command = "py"; Arguments = @("-3.11") },
        @{ Command = "py"; Arguments = @("-3.12") },
        @{ Command = "python"; Arguments = @() }
    )

    foreach ($Candidate in $Candidates) {
        $Command = Get-Command $Candidate.Command -ErrorAction SilentlyContinue
        if (-not $Command) {
            continue
        }

        try {
            & $Candidate.Command @($Candidate.Arguments) -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 11) else 1)" 2>$null
            if ($LASTEXITCODE -eq 0) {
                return @{
                    Command = $Candidate.Command
                    Arguments = $Candidate.Arguments
                }
            }
        } catch {
            continue
        }
    }

    return $null
}

Write-Host "Traffic dashboard installer" -ForegroundColor Cyan

$Python = Find-Python
if (-not $Python) {
    Write-Host "Python 3.11 or newer was not found. Attempting to install Python 3.11..." -ForegroundColor Yellow
    $Winget = Get-Command winget.exe -ErrorAction SilentlyContinue
    if (-not $Winget) {
        throw "Python 3.11+ is required. Install Python from https://www.python.org/downloads/ and rerun install.bat."
    }

    winget.exe install --exact --id Python.Python.3.11 --silent --accept-source-agreements --accept-package-agreements
    if ($LASTEXITCODE -ne 0) {
        throw "Python installation failed. Install Python 3.11+ manually and rerun install.bat."
    }

    $Python = Find-Python
    if (-not $Python) {
        throw "Python was installed but is not available in this terminal. Close this window, reopen it, and rerun install.bat."
    }
}

$VenvPath = Join-Path $ProjectRoot ".venv"
$VenvPython = Join-Path $VenvPath "Scripts\python.exe"

if (-not (Test-Path $VenvPython)) {
    Write-Host "Creating virtual environment..." -ForegroundColor Cyan
    & $Python.Command @($Python.Arguments) -m venv $VenvPath
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to create the virtual environment."
    }
}

Write-Host "Installing Python requirements..." -ForegroundColor Cyan
& $VenvPython -m pip install --upgrade pip
if ($LASTEXITCODE -ne 0) {
    throw "Failed to upgrade pip."
}
& $VenvPython -m pip install -r (Join-Path $ProjectRoot "requirements.txt")
if ($LASTEXITCODE -ne 0) {
    throw "Failed to install project requirements."
}

Write-Host "Downloading YOLO models..." -ForegroundColor Cyan
& $VenvPython -c "from ultralytics import YOLO; YOLO('yolo26n.pt'); YOLO('yolov8s-world.pt')"
if ($LASTEXITCODE -ne 0) {
    throw "Failed to download YOLO models."
}

if (-not (Test-Path (Join-Path $ProjectRoot "config.env"))) {
    Copy-Item (Join-Path $ProjectRoot "config.env.example") (Join-Path $ProjectRoot "config.env")
}

Write-Host ""
Write-Host "Installation complete." -ForegroundColor Green
Write-Host "Edit config.env to change device URLs, or use the dashboard settings panel."

if ($args -contains "-Launch") {
    Write-Host "Starting dashboard..." -ForegroundColor Cyan
    & (Join-Path $ProjectRoot "run.bat")
}
