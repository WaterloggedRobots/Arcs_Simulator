@echo off
rem Makes ArcsPhone.apk (the app is already here, built: this is only needed after a change).
rem Uses the JDK and Android SDK of Android Studio when they are installed; else downloads both once into tools\ (about 500 MB).
setlocal EnableExtensions
cd /d "%~dp0"
set "JDKURL=https://github.com/adoptium/temurin17-binaries/releases/download/jdk-17.0.13%%2B11/OpenJDK17U-jdk_x64_windows_hotspot_17.0.13_11.zip"
set "JDKSHA=6b64255e1bd690b09a135d44ac6b0d6bd4490728a8bad81904941d2789d394c0"
set "SDKURL=https://dl.google.com/android/repository/commandlinetools-win-11076708_latest.zip"

rem ---- a JDK: the one downloaded before, JAVA_HOME, Android Studio's
set "JDK="
if exist "tools\jdk\bin\javac.exe" set "JDK=%~dp0tools\jdk"
if not defined JDK if defined JAVA_HOME if exist "%JAVA_HOME%\bin\javac.exe" call :new "%JAVA_HOME%"
if not defined JDK if exist "%ProgramFiles%\Android\Android Studio\jbr\bin\javac.exe" call :new "%ProgramFiles%\Android\Android Studio\jbr"
if defined JDK goto sdk
echo Downloading a JDK (180 MB) ...
if not exist tools mkdir tools
curl.exe -fL --retry 3 -o tools\jdk.zip "%JDKURL%" || goto failed
certutil -hashfile tools\jdk.zip SHA256 | findstr /i "%JDKSHA%" >nul || (echo The JDK download is damaged. & del tools\jdk.zip & goto failed)
if exist tools\jdkx rmdir /s /q tools\jdkx
mkdir tools\jdkx
tar.exe -xf tools\jdk.zip -C tools\jdkx || goto failed
for /d %%d in (tools\jdkx\*) do move "%%d" tools\jdk >nul
rmdir /s /q tools\jdkx
del tools\jdk.zip
set "JDK=%~dp0tools\jdk"
:sdk
set "JAVA_HOME=%JDK%"

rem ---- the Android SDK: ANDROID_HOME, Android Studio's, the one downloaded before
if defined ANDROID_HOME if exist "%ANDROID_HOME%\build-tools" if exist "%ANDROID_HOME%\platforms" goto build
if exist "%LOCALAPPDATA%\Android\Sdk\build-tools" if exist "%LOCALAPPDATA%\Android\Sdk\platforms" goto build
if exist "tools\sdk\build-tools" if exist "tools\sdk\platforms" goto build
if exist "tools\sdk\cmdline-tools\latest\bin\sdkmanager.bat" goto packages
echo Downloading the Android SDK's command line tools (150 MB) ...
if not exist tools\sdk\cmdline-tools mkdir tools\sdk\cmdline-tools
curl.exe -fL --retry 3 -o tools\sdk.zip "%SDKURL%" || goto failed
tar.exe -xf tools\sdk.zip -C tools\sdk\cmdline-tools || goto failed
move tools\sdk\cmdline-tools\cmdline-tools tools\sdk\cmdline-tools\latest >nul || goto failed
del tools\sdk.zip
:packages
echo Google asks you to accept the SDK's licence: type y and Enter.
call tools\sdk\cmdline-tools\latest\bin\sdkmanager.bat --sdk_root="%~dp0tools\sdk" "build-tools;34.0.0" "platforms;android-34" || goto failed

:build
"%JAVA_HOME%\bin\java.exe" Build.java || goto failed
if /i not "%~1"=="--no-pause" pause
exit /b 0

:new
rem takes a JDK only if it is 17 or newer (Build.java needs that)
findstr /r /c:"JAVA_VERSION=.1[7-9]" /c:"JAVA_VERSION=.[2-9][0-9]" "%~1\release" >nul 2>nul && set "JDK=%~1"
exit /b 0

:failed
echo.
echo FAILED: see above.
if /i not "%~1"=="--no-pause" pause
exit /b 1
