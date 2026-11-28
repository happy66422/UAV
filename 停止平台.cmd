@echo off
powershell.exe -NoProfile -Command "try { Invoke-RestMethod -Uri http://127.0.0.1:8765/api/shutdown -Method Post -ContentType application/json -Body '{}' | Out-Null; Write-Host Stopped } catch { Write-Host $_.Exception.Message; pause }"
