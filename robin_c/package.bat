@echo off
rem package.bat - build the package to share: build\dist\Robin\ (Robin.exe, README.txt, NOTICES.txt)
rem and the same folder zipped, build\dist\Robin-win64.zip.
rem
rem   package.bat          the full build and its headless self-tests (build_view.bat), then the package
rem   package.bat nocheck  package what build\view\ holds from an earlier build, quick or full
rem
rem Robin.exe is robin_view.exe linked again as a GUI program (no console window) with the icon and
rem version information of package\Robin.rc. It opens on Robin alive, as robin_view does. Started
rem from a terminal it prints there; started from Explorer it shows its errors in message boxes.
rem The text files are package\README.txt and the repository's ..\NOTICES.txt (UTF-8 with a BOM, CRLF).
setlocal EnableExtensions
cd /d "%~dp0"

where cl >nul 2>nul
if not errorlevel 1 goto have_cl
set "VCVARS=%ProgramFiles%\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
if exist "%VCVARS%" goto call_vcvars
set "VCVARS=%ProgramFiles%\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat"
if exist "%VCVARS%" goto call_vcvars
set "VCVARS=%ProgramFiles%\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat"
if exist "%VCVARS%" goto call_vcvars
set "VCVARS=%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if exist "%VCVARS%" goto call_vcvars
echo package: cl.exe is not on PATH and no vcvars64.bat was found
exit /b 1
:call_vcvars
call "%VCVARS%" >nul 2>nul
where cl >nul 2>nul
if errorlevel 1 (
    echo package: vcvars64.bat did not put cl.exe on PATH
    exit /b 1
)
:have_cl

set "OUT=build\view"
set "DIST=build\dist"
if /i "%~1"=="nocheck" goto package
echo [%time%] package 1/3 the full build and its self-tests (build_view.bat)
call "%~dp0build_view.bat" || exit /b 1
:package
if not exist %OUT%\obj\app\robin_view.obj (
    echo package: %OUT%\obj\app\robin_view.obj is missing; run build_view.bat first
    exit /b 1
)
echo [%time%] package 2/3 Robin.exe
if exist %DIST% rmdir /s /q %DIST%
mkdir %DIST%\Robin || exit /b 1
rc /nologo /i package /fo %OUT%\obj\app\Robin.res package\Robin.rc || exit /b 1
link /nologo %OUT%\obj\app\robin_view.obj %OUT%\obj\render\*.obj %OUT%\obj\gen\*.obj %OUT%\robin_core.lib %OUT%\pmx.lib user32.lib gdi32.lib opengl32.lib %OUT%\obj\app\Robin.res /SUBSYSTEM:WINDOWS /ENTRY:wmainCRTStartup /IMPLIB:%OUT%\obj\app\Robin.lib /OUT:%DIST%\Robin\Robin.exe || exit /b 1
copy /y package\README.txt %DIST%\Robin\ >nul || exit /b 1
copy /y ..\NOTICES.txt %DIST%\Robin\ >nul || exit /b 1
echo [%time%] package 3/3 Robin-win64.zip
rem Windows' own tar (bsdtar) writes zip files; a tar earlier on PATH (Git's) may not
"%SystemRoot%\System32\tar.exe" -a -c -f %DIST%\Robin-win64.zip -C %DIST% Robin || exit /b 1
echo [%time%] package: done, %DIST%\Robin-win64.zip
exit /b 0
