@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0..\scripts\run-sdk.ps1" python %*
exit /b %errorlevel%
