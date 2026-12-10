Write-Host "========================================" -ForegroundColor Cyan
Write-Host " Flashing ESP32 Autonomous AI Robot... " -ForegroundColor Green
Write-Host "========================================" -ForegroundColor Cyan

& "C:\Program Files\Python310\python.exe" -m platformio run -t upload

if ($LASTEXITCODE -eq 0) {
    Write-Host "`n>>> Upload Successful! Opening Serial Monitor...`n" -ForegroundColor Green
    & "C:\Program Files\Python310\python.exe" -m platformio device monitor -b 115200
} else {
    Write-Host "`n>>> Upload Failed! Make sure ESP32 is plugged in via USB and press BOOT if needed.`n" -ForegroundColor Red
}
