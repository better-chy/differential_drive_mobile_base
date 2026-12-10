@echo off
setlocal
for %%B in ("%ProgramFiles(x86)%\Microsoft\Edge\Application\msedge.exe" "%ProgramFiles%\Microsoft\Edge\Application\msedge.exe" "%LOCALAPPDATA%\Microsoft\Edge\Application\msedge.exe" "%ProgramFiles%\Google\Chrome\Application\chrome.exe" "%ProgramFiles(x86)%\Google\Chrome\Application\chrome.exe" "%LOCALAPPDATA%\Google\Chrome\Application\chrome.exe") do (
    if exist "%%~B" (
        start "" "%%~B" "%~dp0index.html"
        exit /b
    )
)
for /d %%D in ("%ProgramFiles(x86)%\Microsoft\EdgeCore\*" "%ProgramFiles%\Microsoft\EdgeCore\*") do (
    if exist "%%~fD\msedge.exe" (
        start "" "%%~fD\msedge.exe" "%~dp0index.html"
        exit /b
    )
)
start "" "%~dp0index.html"
