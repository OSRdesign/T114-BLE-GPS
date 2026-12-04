# Copies the built firmware to the T114 UF2 bootloader drive.
# 1) Double-tap the RST button on the T114 (a drive appears, usually named HT-n5262).
# 2) Run:  powershell -File tools\flash.ps1
$uf2 = Join-Path $PSScriptRoot "..\.pio\build\t114\firmware.uf2"
if (-not (Test-Path $uf2)) { Write-Error "Build first: pio run"; exit 1 }
$vol = Get-Volume | Where-Object { $_.FileSystemLabel -like "HT-n5262*" -or $_.FileSystemLabel -like "*T114*" } | Select-Object -First 1
if (-not $vol) { Write-Error "Bootloader drive not found. Double-tap RST on the T114."; exit 1 }
Copy-Item $uf2 "$($vol.DriveLetter):\" -Force
Write-Host "Copied to $($vol.DriveLetter):\ - the board reboots by itself."
