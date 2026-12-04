@echo off
rem build.bat - from a clean checkout to a finished round-trip verification, in one command.
rem
rem   build.bat         compile the library and tools, run the refusal tests, regenerate
rem                     generated\ from the model folder next to robin_c, compile the
rem                     generated data, and verify all 16 files byte for byte
rem   build.bat nogen   same, but compile the generated\ sources as they are (no regeneration)
rem   build.bat clean   delete build\
rem
rem Needs MSVC (cl.exe). If cl is not on PATH, vcvars64.bat is located and called.
rem Exit code 0 only if every step and every check passed.
setlocal EnableExtensions
cd /d "%~dp0"

if /i "%~1"=="clean" goto clean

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
set "VCVARS=%ProgramFiles(x86)%\Microsoft Visual Studio\18\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if exist "%VCVARS%" goto call_vcvars
echo build: cl.exe is not on PATH and no vcvars64.bat was found
exit /b 1
:call_vcvars
rem vcvars64 prints a harmless "'vswhere.exe' is not recognized" line on some machines
call "%VCVARS%" >nul 2>nul
where cl >nul 2>nul
if errorlevel 1 (
    echo build: vcvars64.bat did not put cl.exe on PATH
    exit /b 1
)
:have_cl

rem C, not C++ (/TC; every cl call below is compile-only, link.exe links); warnings at /W4
rem with the CRT deprecation noise off
set "CFLAGS=/nologo /TC /std:c11 /W4 /O2 /D_CRT_SECURE_NO_WARNINGS /Iinclude"

if not exist build\obj\lib mkdir build\obj\lib
if not exist build\obj\tools mkdir build\obj\tools
if not exist build\obj\gen mkdir build\obj\gen
del /q build\obj\gen\*.obj >nul 2>nul

echo [%time%] 1/5 compile the PMX library (src\), the generator and the refusal tests
cl %CFLAGS% /MP /c src\*.c /Fobuild\obj\lib\ || exit /b 1
lib /nologo /OUT:build\pmx.lib build\obj\lib\*.obj || exit /b 1
cl %CFLAGS% /MP /c /Itools tools\pmxgen.c tools\pmx_reject_test.c /Fobuild\obj\tools\ || exit /b 1
link /nologo build\obj\tools\pmxgen.obj build\pmx.lib /OUT:build\pmxgen.exe || exit /b 1
link /nologo build\obj\tools\pmx_reject_test.obj build\pmx.lib /OUT:build\pmx_reject_test.exe || exit /b 1

echo [%time%] 2/5 refusal tests: unsupported input must stop the reader, writer and generator
if exist build\reject rmdir /s /q build\reject
.\build\pmx_reject_test.exe --folders build/reject || exit /b 1
for %%D in (nan inf sdef other_file) do call :expect_generator_refusal %%D || exit /b 1

if /i "%~1"=="nogen" goto skip_gen
echo [%time%] 3/5 generate C data from the model folder into generated\
.\build\pmxgen.exe --output generated --name robin || exit /b 1
goto compile_gen
:skip_gen
echo [%time%] 3/5 skipped: using generated\ as it is
:compile_gen

echo [%time%] 4/5 compile the generated data and the verifier
if not exist generated\robin_sources.rsp (
    echo build: generated\robin_sources.rsp is missing; run build.bat without nogen
    exit /b 1
)
cl %CFLAGS% /MP /c /Igenerated @generated\robin_sources.rsp /Fobuild\obj\gen\ || exit /b 1
cl %CFLAGS% /c /Itools /Igenerated tools\pmx_verify.c /Fobuild\obj\tools\ || exit /b 1
link /nologo build\obj\tools\pmx_verify.obj build\obj\gen\*.obj build\pmx.lib /OUT:build\pmx_verify.exe || exit /b 1

echo [%time%] 5/5 verify: write all files from the compiled-in data and compare with the originals
.\build\pmx_verify.exe --output build\out
set "RC=%errorlevel%"
echo [%time%] done, exit code %RC%
exit /b %RC%

:expect_generator_refusal
rem pmxgen must fail on build\reject\<name> and say why
.\build\pmxgen.exe --input build/reject/%1 --output build/reject/%1_out > build\reject\%1.log 2>&1
if not errorlevel 1 (
    echo FAIL  pmxgen accepted build/reject/%1
    exit /b 1
)
for /f "delims=" %%L in ('findstr /c:"pmxgen: error:" build\reject\%1.log') do echo PASS  pmxgen refuses %1: %%L
exit /b 0

:clean
if exist build rmdir /s /q build
echo removed build\
exit /b 0
