$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ProjectRoot

$VenvPython = Join-Path $ProjectRoot ".venv\Scripts\python.exe"
if (-not (Test-Path $VenvPython)) {
    throw "The project is not installed. Double-click install.bat first."
}

$env:PYTHONUTF8 = "1"
$Port = 8001
if (Test-Path (Join-Path $ProjectRoot "config.env")) {
    foreach ($Line in Get-Content (Join-Path $ProjectRoot "config.env")) {
        if ($Line -match '^\s*PORT\s*=') {
            $Port = ($Line -split '=', 2)[1].Trim().Trim('"').Trim("'")
        }
    }
}

Start-Process "http://127.0.0.1:$Port"
& $VenvPython (Join-Path $ProjectRoot "main.py")
