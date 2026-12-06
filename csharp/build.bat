@echo off
rem ==========================================================================
rem  AUBO ARCS Simulator, C# edition: one-click build for Windows.
rem    1. checks for the .NET 8 SDK (installs it with winget when missing)
rem    2. builds and publishes the desktop app to csharp\dist\ArcsSimulator
rem    3. sets up the Python venv for camera / gimbal scripts (optional; skipped without Python)
rem  Run it by double-clicking, or from a terminal: csharp\build.bat
rem ==========================================================================
setlocal EnableExtensions
cd /d "%~dp0"
set "ROOT=%~dp0.."
set "OUT=%~dp0dist\ArcsSimulator"

echo.
echo === AUBO ARCS Simulator (C#) build ===
echo.

where dotnet >nul 2>nul
if errorlevel 1 goto :install_dotnet
dotnet --list-sdks | findstr /b "8." >nul
if errorlevel 1 goto :install_dotnet
goto :have_dotnet

:install_dotnet
echo The .NET 8 SDK was not found. Installing it with winget...
where winget >nul 2>nul
if errorlevel 1 (
  echo winget is not available. Install the .NET 8 SDK from https://dotnet.microsoft.com/download/dotnet/8.0 and run build.bat again.
  goto :fail
)
winget install --id Microsoft.DotNet.SDK.8 -e --accept-source-agreements --accept-package-agreements
if errorlevel 1 goto :fail
set "PATH=%ProgramFiles%\dotnet;%PATH%"

:have_dotnet
echo [1/3] Restoring and building...
dotnet build "%~dp0ArcsSim.sln" -c Release
if errorlevel 1 goto :fail

echo.
echo [2/3] Publishing the app to %OUT% ...
if exist "%OUT%" rmdir /s /q "%OUT%"
dotnet publish "%~dp0src\ArcsSim.Desktop\ArcsSim.Desktop.csproj" -c Release -r win-x64 --self-contained true -o "%OUT%"
if errorlevel 1 goto :fail

echo.
echo [3/3] Python for camera scripts, webcams and gimbal drivers (optional)...
set "PY="
where py >nul 2>nul && set "PY=py -3"
if not defined PY ( where python >nul 2>nul && set "PY=python" )
if not defined PY (
  echo Python was not found: the app runs, but OpenCV camera scripts, webcams and gimbals need Python 3.10+.
  goto :done
)
if not exist "%ROOT%\.venv-py\Scripts\python.exe" (
  %PY% -m venv "%ROOT%\.venv-py"
  if errorlevel 1 ( echo Could not make the Python venv; camera scripts will use the system Python. & goto :done )
)
"%ROOT%\.venv-py\Scripts\python.exe" -m pip install --upgrade pip >nul
"%ROOT%\.venv-py\Scripts\python.exe" -m pip install -r "%~dp0python\requirements.txt"
if errorlevel 1 echo Some Python packages did not install; camera scripts that need them will show an error.

:done
echo.
echo Build finished: %OUT%\ArcsSimulator.exe
echo (the headless server alone: %OUT%\ArcsSim.Server.exe, then open http://127.0.0.1:5000)
echo.
if /i not "%~1"=="--no-pause" pause
exit /b 0

:fail
echo.
echo BUILD FAILED. See the messages above.
if /i not "%~1"=="--no-pause" pause
exit /b 1
