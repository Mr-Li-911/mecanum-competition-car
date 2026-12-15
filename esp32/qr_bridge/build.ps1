param([switch]$Race)
$ErrorActionPreference = 'Stop'
if (-not $env:IDF_PATH) { throw 'Open an ESP-IDF PowerShell terminal first.' }
$flag = if ($Race) { 'OFF' } else { 'ON' }
Push-Location $PSScriptRoot
try {
    python "$env:IDF_PATH/tools/idf.py" "-DQR_BLE_DEBUG=$flag" build
    if ($LASTEXITCODE -ne 0) { throw 'ESP32-S3 build failed' }
} finally {
    Pop-Location
}
