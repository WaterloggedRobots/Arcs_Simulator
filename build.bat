@echo off
rem ==========================================================================
rem  AUBO ARCS Simulator: one-click build for Windows.
rem  Makes dist\ArcsSimulator, a folder that runs on its own (copy it anywhere):
rem    ArcsSimulator.exe   the app, one file with .NET inside (nothing to install)
rem    backend\            Python helpers, robot model, web page (and state\ at run time)
rem    user_files\         settings, saved paths, exports, meshes, scripts, gimbal models
rem    build\python\       a private Python for camera scripts, webcams and gimbal drivers
rem    build\voice\        the speech model for voice control
rem  Steps:
rem    1. checks for the .NET 8 SDK (installs it with winget when missing)
rem    2. publishes the app as a single self-contained exe
rem    3. copies backend\ (replaced) and user_files\ (only files the dist lacks: your data stays;
rem       the shipped camera scripts and the block demo are updated when the repo has a newer copy)
rem    4. installs embeddable Python 3.12 once, then brings its packages up to date on every build
rem       (requirements.txt, pyorbbecsdk2)
rem    5. downloads the speech model for voice control once (163 MB, into build\voice)
rem  Run it by double-clicking, or from a terminal: build.bat [--no-pause] [--no-python] [--no-voice]
rem ==========================================================================
setlocal EnableExtensions
cd /d "%~dp0"
set "ROOT=%~dp0"
set "OUT=%~dp0dist\ArcsSimulator"
set "PUB=%~dp0build\publish"
set "PYVER=3.12.10"
set "NOPAUSE="
set "NOPY="
set "NOVOICE="
set "VMODEL=sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17"
set "VSHA=7d1efa2138a65b0b488df37f8b89e3d91a60676e416f515b952358d83dfd347e"
for %%a in (%*) do (
  if /i "%%~a"=="--no-pause" set "NOPAUSE=1"
  if /i "%%~a"=="--no-python" set "NOPY=1"
  if /i "%%~a"=="--no-voice" set "NOVOICE=1"
)

echo.
echo === AUBO ARCS Simulator build ===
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
echo [1/5] Publishing ArcsSimulator.exe (single file, .NET included)...
if exist "%PUB%" rmdir /s /q "%PUB%"
dotnet publish "%ROOT%src\ArcsSim.Desktop\ArcsSim.Desktop.csproj" -c Release -r win-x64 --self-contained true ^
  -p:PublishSingleFile=true -p:IncludeNativeLibrariesForSelfExtract=true -p:EnableCompressionInSingleFile=true ^
  -p:DebugType=embedded -o "%PUB%"
if errorlevel 1 goto :fail

echo.
echo [2/5] Laying out %OUT% ...
if not exist "%OUT%" mkdir "%OUT%"
copy /y "%PUB%\ArcsSimulator.exe" "%OUT%\ArcsSimulator.exe" >nul
if errorlevel 1 ( echo Could not write ArcsSimulator.exe: is the app still running? & goto :fail )
rem native libraries Silk.NET loads from disk: SDL2 (game controller), Assimp (mesh import), in backend\native
if not exist "%OUT%\backend\native" mkdir "%OUT%\backend\native"
for %%F in (SDL2.dll Assimp64.dll) do if exist "%PUB%\%%F" copy /y "%PUB%\%%F" "%OUT%\backend\native\%%F" >nul
for %%F in (SDL2.dll Assimp64.dll) do if exist "%OUT%\%%F" del /q "%OUT%\%%F"
rem program parts of backend\ are replaced; backend\state (autosave) is kept
robocopy "%ROOT%backend\python" "%OUT%\backend\python" /MIR /XD __pycache__ /NFL /NDL /NJH /NJS /NP >nul
robocopy "%ROOT%backend\wwwroot" "%OUT%\backend\wwwroot" /MIR /NFL /NDL /NJH /NJS /NP >nul
robocopy "%ROOT%backend\robot\aubo-i5-full-master\aubo_description\urdf" "%OUT%\backend\robot\aubo-i5-full-master\aubo_description\urdf" /MIR /NFL /NDL /NJH /NJS /NP >nul
robocopy "%ROOT%backend\robot\aubo-i5-full-master\aubo_description\meshes" "%OUT%\backend\robot\aubo-i5-full-master\aubo_description\meshes" /MIR /NFL /NDL /NJH /NJS /NP >nul
copy /y "%ROOT%backend\layouts.json" "%OUT%\backend\layouts.json" >nul
if not exist "%OUT%\backend\state" mkdir "%OUT%\backend\state"

echo.
echo [3/5] user_files (only files the dist folder does not have yet)...
robocopy "%ROOT%user_files" "%OUT%\user_files" /E /XC /XN /XO /XD __pycache__ /NFL /NDL /NJH /NJS /NP >nul
rem the camera scripts shipped in user_files\cam_scripts are updated when the repo's copy is newer (your own scripts stay)
robocopy "%ROOT%user_files\cam_scripts" "%OUT%\user_files\cam_scripts" /E /XO /XD __pycache__ /NFL /NDL /NJH /NJS /NP >nul
rem the same for the shipped block demo and its script
robocopy "%ROOT%user_files\paths" "%OUT%\user_files\paths" "Block demo*.arcspath" /XO /NFL /NDL /NJH /NJS /NP >nul
robocopy "%ROOT%user_files\scripts" "%OUT%\user_files\scripts" block_demo.py /XO /NFL /NDL /NJH /NJS /NP >nul

echo.
echo [4/5] Python for camera scripts, webcams and gimbal drivers...
if defined NOPY ( echo skipped ^(--no-python^) & goto :voice )
set "PYDIR=%OUT%\build\python"
if exist "%PYDIR%\python.exe" goto :py_packages
echo Downloading embeddable Python %PYVER% ...
if not exist "%PYDIR%" mkdir "%PYDIR%"
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$ErrorActionPreference='Stop'; [Net.ServicePointManager]::SecurityProtocol='Tls12';" ^
  "Invoke-WebRequest 'https://www.python.org/ftp/python/%PYVER%/python-%PYVER%-embed-amd64.zip' -OutFile '%PYDIR%\py.zip';" ^
  "Expand-Archive -Force '%PYDIR%\py.zip' '%PYDIR%'; Remove-Item '%PYDIR%\py.zip';" ^
  "$pth = Get-ChildItem '%PYDIR%' -Filter 'python*._pth' | Select-Object -First 1;" ^
  "(Get-Content $pth.FullName) -replace '^#\s*import site','import site' | Set-Content $pth.FullName;" ^
  "Invoke-WebRequest 'https://bootstrap.pypa.io/get-pip.py' -OutFile '%PYDIR%\get-pip.py'"
if errorlevel 1 ( echo Could not download Python: the app runs, but camera scripts, webcams and gimbals need it. Run build.bat again when online. & goto :voice )
"%PYDIR%\python.exe" "%PYDIR%\get-pip.py" --no-warn-script-location
if errorlevel 1 ( echo pip did not install. & goto :voice )
del "%PYDIR%\get-pip.py" >nul 2>nul

:py_packages
"%PYDIR%\python.exe" -m pip install --no-warn-script-location --upgrade -r "%ROOT%backend\python\requirements.txt"
if errorlevel 1 echo Some Python packages did not install; camera scripts that need them will show an error.
rem Orbbec depth cameras (Gemini 335...) for the face / box tracking scripts; optional: without it they use OpenCV's Orbbec support
"%PYDIR%\python.exe" -m pip install --no-warn-script-location --upgrade pyorbbecsdk2
if errorlevel 1 echo pyorbbecsdk2 did not install; the Orbbec scripts fall back to OpenCV's Orbbec support.
rem Intel RealSense D400 cameras; optional too
"%PYDIR%\python.exe" -m pip install --no-warn-script-location --upgrade pyrealsense2
if errorlevel 1 echo pyrealsense2 did not install; the RealSense scripts won't work.
rem optional: only for robot passwords other than the default
"%PYDIR%\python.exe" -m pip install --no-warn-script-location pyaubo-sdk >nul 2>nul

:voice
echo.
echo [5/5] Speech model for voice control...
if defined NOVOICE ( echo skipped ^(--no-voice^) & goto :done )
set "VDIR=%OUT%\build\voice"
if exist "%VDIR%\model.int8.onnx" if exist "%VDIR%\tokens.txt" ( echo already there & goto :done )
echo Downloading %VMODEL% (163 MB, once)...
if not exist "%VDIR%\tmp" mkdir "%VDIR%\tmp"
"%SystemRoot%\System32\curl.exe" -L --fail --retry 3 -o "%VDIR%\tmp\model.tar.bz2" "https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/%VMODEL%.tar.bz2"
if errorlevel 1 goto :voice_failed
rem unpacked in tmp and moved only when whole, so a broken download is fetched again next time
powershell -NoProfile -ExecutionPolicy Bypass -Command "if ((Get-FileHash -Algorithm SHA256 '%VDIR%\tmp\model.tar.bz2').Hash -ne '%VSHA%') { exit 1 }"
if errorlevel 1 goto :voice_failed
rem the tar of older Windows 10 can't read .bz2: the bundled Python can
"%SystemRoot%\System32\tar.exe" -xf "%VDIR%\tmp\model.tar.bz2" -C "%VDIR%\tmp" 2>nul
if errorlevel 1 "%OUT%\build\python\python.exe" -c "import sys, tarfile; tarfile.open(sys.argv[1]).extractall(sys.argv[2])" "%VDIR%\tmp\model.tar.bz2" "%VDIR%\tmp"
for %%F in (LICENSE README.md tokens.txt model.int8.onnx) do move /y "%VDIR%\tmp\%VMODEL%\%%F" "%VDIR%\%%F" >nul
if not exist "%VDIR%\model.int8.onnx" goto :voice_failed
rmdir /s /q "%VDIR%\tmp"
goto :done

:voice_failed
if exist "%VDIR%\tmp" rmdir /s /q "%VDIR%\tmp"
echo Could not download the speech model: the app runs, but voice control needs it. Run build.bat again when online.

:done
echo.
echo Build finished: %OUT%
echo   run %OUT%\ArcsSimulator.exe  (add --web for the browser page on http://127.0.0.1:5000)
echo   the whole ArcsSimulator folder can be copied to another PC.
echo.
if not defined NOPAUSE pause
exit /b 0

:fail
echo.
echo BUILD FAILED. See the messages above.
if not defined NOPAUSE pause
exit /b 1
