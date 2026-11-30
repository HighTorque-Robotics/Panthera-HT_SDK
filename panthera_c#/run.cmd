@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0..\scripts\run-sdk.ps1" csharp %*
exit /b %errorlevel%
