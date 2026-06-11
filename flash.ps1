# ============================================================================
#  flash.ps1  -  Compile + Upload ScentraWatch sekali jalan
#  Pakai:   .\flash.ps1            (auto pakai COM9)
#           .\flash.ps1 -Port COM5 (kalau port beda)
#           .\flash.ps1 -OnlyBuild (compile aja, tanpa upload)
# ============================================================================
param(
  [string]$Port = "COM9",
  [switch]$OnlyBuild
)

# Library ada di path ASCII (folder asli mengandung huruf Jepang yg bikin gcc error)
$env:ARDUINO_DIRECTORIES_USER = "D:\ScentraArduino"
Set-Location "D:\01. Adam\03. Coding\TesterScentra"
$fqbn = "esp32:esp32:esp32s3:PartitionScheme=huge_app"

Write-Host ">> Compile..." -ForegroundColor Cyan
arduino-cli compile --fqbn $fqbn .
if ($LASTEXITCODE -ne 0) { Write-Host "!! COMPILE GAGAL" -ForegroundColor Red; exit 1 }

if ($OnlyBuild) { Write-Host ">> Selesai (compile saja)" -ForegroundColor Green; exit 0 }

Write-Host ">> Upload ke $Port..." -ForegroundColor Cyan
arduino-cli upload -p $Port --fqbn $fqbn .
if ($LASTEXITCODE -ne 0) {
  Write-Host "!! UPLOAD GAGAL. Coba: cek kabel USB-C (harus bisa data), saklar ON," -ForegroundColor Red
  Write-Host "   atau masuk mode bootloader: TAHAN tombol BOOT, colok/RESET, lepas BOOT." -ForegroundColor Yellow
  exit 1
}
Write-Host ">> SELESAI! Lihat layar smartwatch." -ForegroundColor Green
