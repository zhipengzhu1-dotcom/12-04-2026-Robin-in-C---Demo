@echo off
rem build_view.bat - build the Robin viewer (robin_view.exe), its headless tools and tests, in one command.
rem
rem   build_view.bat         compile and link everything into build\view\ from scratch, then run
rem                          the headless self-tests (image codecs, math, scene, cameras, vertex
rem                          arrays, skeletons, IK, morphs, skinning, pose files, timing, and the
rem                          physics tests: known answers and quick whole-rig runs, and the Robin
rem                          alive tests)
rem   build_view.bat check   the same, then every check: the 12 decoded textures against ffmpeg
rem                          (ffmpeg on PATH is needed for this check only), the preset screenshots
rem                          in build\view\shots\, capture determinism, a 300-frame window run, the
rem                          seven test poses dumped by rv_posedump into build\view\dumps\ (with and
rem                          without physics), the posed screenshots build\view\shots\pose_*.png and
rem                          demo_*.png, a 300-frame window run of the moving test, the full physics
rem                          tests, the five test motions dumped by rv_motiondump into
rem                          build\view\motiondumps\, sequence-capture determinism, frames of each
rem                          test motion in build\view\shots\motion_*\, then Robin alive: 120 s of
rem                          rv_alivedump into build\view\alive\ (determinism, two seeds), alive
rem                          sequence-capture determinism, and frames of each action in
rem                          build\view\shots\alive_*\
rem   build_view.bat quick NAME... [options]
rem                          the short loop: recompile src\ and core\ (the generated data only when
rem                          build\view\ has none), link rv_alivetest.exe, rv_alivedump.exe and
rem                          robin_view.exe, then run rv_alivetest NAME... [options]; the exit code is
rem                          the tests'. With no NAME it lists the tests. The other programs in
rem                          build\view\ are left as the last full build made them.
rem   build_view.bat clean   delete build\view\
rem
rem In a fresh checkout or worktree generated\ does not exist yet: build.bat runs first to make it.
rem
rem core\ (codecs, math, scene, cameras, simulation, physics, skeleton, morphs, skinning, pose and
rem motion files, Robin alive) is a library that the tests, rv_posedump.exe, rv_motiondump.exe and
rem rv_alivedump.exe link with no
rem window or GL library at all; render\ (GL loader, WGL window, renderer) goes only into
rem robin_view.exe. generated\ is compiled as it is. build.bat and its outputs are not touched. The
rem test poses and motions are read from ..\robin_oracle\poses\ and ..\robin_oracle\motions\.
rem
rem The viewer shows the body alone by default (--models body,wings,microphone brings the others
rem back) and simulates the body's rigid bodies (--no-physics turns that off). The window shows Robin
rem alive unless --demo, --motion, --pose or --no-alive is given; captures stay as they were.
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
echo build_view: cl.exe is not on PATH and no vcvars64.bat was found
exit /b 1
:call_vcvars
call "%VCVARS%" >nul 2>nul
where cl >nul 2>nul
if errorlevel 1 (
    echo build_view: vcvars64.bat did not put cl.exe on PATH
    exit /b 1
)
:have_cl

rem C (/TC), warnings at /W4 and treated as errors; every cl call is compile-only, link.exe links
set "CFLAGS=/nologo /TC /std:c11 /W4 /WX /O2 /D_CRT_SECURE_NO_WARNINGS /Iinclude /Icore"
set "OUT=build\view"
set "GENOBJ=%OUT%\obj\gen\*.obj"
set "POSES=..\robin_oracle\poses"
set "MOTIONS=..\robin_oracle\motions"
if not exist generated\robin_sources.rsp (
    echo build_view: generated\ is missing, as in a fresh checkout: running build.bat first
    call "%~dp0build.bat" || exit /b 1
)
if not exist generated\robin_sources.rsp (
    echo build_view: generated\robin_sources.rsp is missing; run build.bat first
    exit /b 1
)
if /i "%~1"=="quick" goto quick
if exist %OUT%\obj rmdir /s /q %OUT%\obj
for %%D in (pmx core gen render app tests) do mkdir %OUT%\obj\%%D

echo [%time%] 1/6 PMX library (src\)
cl %CFLAGS% /MP /c src\*.c /Fo%OUT%\obj\pmx\ || exit /b 1
lib /nologo /OUT:%OUT%\pmx.lib %OUT%\obj\pmx\*.obj || exit /b 1

echo [%time%] 2/6 core library (core\: no window, no GL)
cl %CFLAGS% /MP /c core\*.c /Fo%OUT%\obj\core\ || exit /b 1
lib /nologo /OUT:%OUT%\robin_core.lib %OUT%\obj\core\*.obj || exit /b 1

echo [%time%] 3/6 generated data
cl %CFLAGS% /MP /c /Igenerated @generated\robin_sources.rsp /Fo%OUT%\obj\gen\ || exit /b 1
rem tells build_view.bat quick that the generated data is compiled
> %OUT%\obj\gen.ok echo compiled from generated\

echo [%time%] 4/6 headless tests, rv_posedump, rv_motiondump and rv_alivedump (linked without user32, gdi32 or opengl32)
cl %CFLAGS% /MP /c /Igenerated tests\*.c /Fo%OUT%\obj\tests\ || exit /b 1
link /nologo %OUT%\obj\tests\rv_texcheck.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_texcheck.exe || exit /b 1
link /nologo %OUT%\obj\tests\rv_coretest.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_coretest.exe || exit /b 1
link /nologo %OUT%\obj\tests\rv_posetest.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_posetest.exe || exit /b 1
link /nologo %OUT%\obj\tests\rv_phystest.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_phystest.exe || exit /b 1
link /nologo %OUT%\obj\tests\rv_alivetest.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_alivetest.exe || exit /b 1
cl %CFLAGS% /MP /c /Igenerated app\rv_posedump.c app\rv_motiondump.c app\rv_alivedump.c /Fo%OUT%\obj\app\ || exit /b 1
link /nologo %OUT%\obj\app\rv_posedump.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_posedump.exe || exit /b 1
link /nologo %OUT%\obj\app\rv_motiondump.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_motiondump.exe || exit /b 1
link /nologo %OUT%\obj\app\rv_alivedump.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_alivedump.exe || exit /b 1

echo [%time%] 5/6 viewer (render\, app\)
cl %CFLAGS% /MP /c /Irender render\*.c /Fo%OUT%\obj\render\ || exit /b 1
cl %CFLAGS% /c /Irender /Igenerated app\robin_view.c /Fo%OUT%\obj\app\ || exit /b 1
link /nologo %OUT%\obj\app\robin_view.obj %OUT%\obj\render\*.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib user32.lib gdi32.lib opengl32.lib /OUT:%OUT%\robin_view.exe || exit /b 1

echo [%time%] 6/6 headless self-tests
.\%OUT%\rv_texcheck.exe selftest || exit /b 1
.\%OUT%\rv_coretest.exe || exit /b 1
.\%OUT%\rv_posetest.exe --poses %POSES% || exit /b 1
.\%OUT%\rv_phystest.exe --motions %MOTIONS% || exit /b 1
.\%OUT%\rv_alivetest.exe || exit /b 1
if /i not "%~1"=="check" goto done

echo [%time%] check 1/14 the 12 decoded textures against ffmpeg (reference decoder, test only)
where ffmpeg >nul 2>nul
if errorlevel 1 (
    echo build_view: ffmpeg is not on PATH; it is needed for this check only
    exit /b 1
)
if exist %OUT%\texcheck rmdir /s /q %OUT%\texcheck
.\%OUT%\rv_texcheck.exe dump %OUT%\texcheck || exit /b 1
for /f "usebackq tokens=1,2" %%A in ("%OUT%\texcheck\list.txt") do (
    ffmpeg -v error -y -i %OUT%\texcheck\%%A.%%B -f rawvideo -pix_fmt rgba %OUT%\texcheck\%%A.ref.rgba || exit /b 1
)
.\%OUT%\rv_texcheck.exe compare %OUT%\texcheck || exit /b 1

rem The presets frame the body alone, which is all the scene holds by default; the wide presets
rem frame every model in the scene, so they are also taken with all three models.
echo [%time%] check 2/14 screenshots of the presets in %OUT%\shots\ (the body; physics reset at rest)
for %%P in (front back side three_quarter face) do (
    .\%OUT%\robin_view.exe --capture %OUT%\shots\%%P.png --preset %%P --size 900x1200 || exit /b 1
)
for %%P in (front_wide back_wide) do (
    .\%OUT%\robin_view.exe --capture %OUT%\shots\%%P.png --preset %%P --size 1600x1200 || exit /b 1
)
.\%OUT%\robin_view.exe --capture %OUT%\shots\explicit.png --eye 12,19,-14 --target 0,15,0 --size 900x1200 || exit /b 1
for %%P in (front_wide back_wide) do (
    .\%OUT%\robin_view.exe --capture %OUT%\shots\all_models_%%P.png --models body,wings,microphone --preset %%P --size 1600x1200 || exit /b 1
)
.\%OUT%\robin_view.exe --capture %OUT%\shots\all_models_explicit_nophys.png --models all --no-physics --eye 12,19,-14 --target 0,15,0 --size 900x1200 || exit /b 1

echo [%time%] check 3/14 capture determinism: the same command twice gives the same bytes
.\%OUT%\robin_view.exe --capture %OUT%\shots\front_again.png --preset front --size 900x1200 || exit /b 1
fc /b %OUT%\shots\front.png %OUT%\shots\front_again.png >nul
if errorlevel 1 (
    echo FAIL  front.png and front_again.png differ
    exit /b 1
)
echo PASS  front.png and front_again.png are byte-identical
.\%OUT%\robin_view.exe --capture %OUT%\shots\face_again.png --preset face --size 900x1200 || exit /b 1
fc /b %OUT%\shots\face.png %OUT%\shots\face_again.png >nul
if errorlevel 1 (
    echo FAIL  face.png and face_again.png differ
    exit /b 1
)
echo PASS  face.png and face_again.png are byte-identical

echo [%time%] check 4/14 window: 300 frames, average frame time and physics time (the body, physics on, Robin alive: the window default)
.\%OUT%\robin_view.exe --frames 300 || exit /b 1

echo [%time%] check 5/14 rv_posedump: the seven test poses, each model, with physics and without, into %OUT%\dumps\
if exist %OUT%\dumps rmdir /s /q %OUT%\dumps
for %%P in (p0_rest p1_upper_fk p2_legs_fk p3_legs_ik p4_root_move p5_morphs p6_combo) do (
    for %%M in (body wings microphone) do (
        .\%OUT%\rv_posedump.exe --model %%M --pose %POSES%\%%P.pose.txt --verts %OUT%\dumps\%%P.%%M.verts.bin --bones %OUT%\dumps\%%P.%%M.bones.txt --quiet || exit /b 1
        .\%OUT%\rv_posedump.exe --model %%M --pose %POSES%\%%P.pose.txt --no-physics --verts %OUT%\dumps\nophys\%%P.%%M.verts.bin --bones %OUT%\dumps\nophys\%%P.%%M.bones.txt --quiet || exit /b 1
    )
)
.\%OUT%\rv_posedump.exe --model body --pose %POSES%\p6_combo.pose.txt --verts %OUT%\dumps\p6_again.body.verts.bin --bones %OUT%\dumps\p6_again.body.bones.txt || exit /b 1
fc /b %OUT%\dumps\p6_combo.body.verts.bin %OUT%\dumps\p6_again.body.verts.bin >nul || (echo FAIL  rv_posedump p6 vertices differ run to run & exit /b 1)
fc /b %OUT%\dumps\p6_combo.body.bones.txt %OUT%\dumps\p6_again.body.bones.txt >nul || (echo FAIL  rv_posedump p6 bones differ run to run & exit /b 1)
echo PASS  rv_posedump gives byte-identical dumps run to run
.\%OUT%\rv_posedump.exe --model body --pose %POSES%\p6_combo.pose.txt --seconds 3 --bones %OUT%\dumps\p6_held3s.body.bones.txt || exit /b 1
.\%OUT%\rv_posedump.exe --model body --pose %POSES%\p6_combo.pose.txt --seconds 3 --bones %OUT%\dumps\p6_held3s_again.body.bones.txt --quiet || exit /b 1
fc /b %OUT%\dumps\p6_held3s.body.bones.txt %OUT%\dumps\p6_held3s_again.body.bones.txt >nul || (echo FAIL  rv_posedump --seconds 3 differs run to run & exit /b 1)
echo PASS  rv_posedump --seconds 3 (3 s of physics holding p6) gives byte-identical bones run to run
> %OUT%\dumps\bad.pose.txt echo bone	no-such-bone	0	0	0	0	0	0	1
.\%OUT%\rv_posedump.exe --model body --pose %OUT%\dumps\bad.pose.txt --quiet 2>nul
if not errorlevel 1 (
    echo FAIL  rv_posedump accepted a pose file naming a bone no model has
    exit /b 1
)
echo PASS  rv_posedump refuses a pose file naming a bone no model has (exit code not 0)
del %OUT%\dumps\bad.pose.txt

echo [%time%] check 6/14 posed screenshots in %OUT%\shots\ (600x800)
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p1_upper_fk.png --pose %POSES%\p1_upper_fk.pose.txt --preset three_quarter --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p2_legs_fk.png --pose %POSES%\p2_legs_fk.pose.txt --preset three_quarter --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p2_legs_fk_side.png --pose %POSES%\p2_legs_fk.pose.txt --preset side --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p3_legs_ik.png --pose %POSES%\p3_legs_ik.pose.txt --preset three_quarter --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p3_legs_ik_side.png --pose %POSES%\p3_legs_ik.pose.txt --preset side --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p4_root_move.png --pose %POSES%\p4_root_move.pose.txt --eye -12,14,-45 --target 3,11.5,-2 --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p4_root_move_back.png --pose %POSES%\p4_root_move.pose.txt --eye 18,15,40 --target 3,12,-2 --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p4_root_move_side.png --pose %POSES%\p4_root_move.pose.txt --eye 45,8,-14 --target 3,8,-2 --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p5_morphs.png --pose %POSES%\p5_morphs.pose.txt --preset face --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p6_combo.png --pose %POSES%\p6_combo.pose.txt --preset three_quarter --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p6_combo_back.png --pose %POSES%\p6_combo.pose.txt --preset back --size 600x800 || exit /b 1
rem the rest pose file against no pose at all, in the same scene (the body) and the same mode
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p0_rest.png --pose %POSES%\p0_rest.pose.txt --preset front --size 900x1200 || exit /b 1
fc /b %OUT%\shots\front.png %OUT%\shots\pose_p0_rest.png >nul || (echo FAIL  the rest pose file does not give the unposed picture & exit /b 1)
echo PASS  pose_p0_rest.png is byte-identical to the unposed front.png (physics on)
.\%OUT%\robin_view.exe --capture %OUT%\shots\front_nophys.png --no-physics --preset front --size 900x1200 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\pose_p0_rest_nophys.png --no-physics --pose %POSES%\p0_rest.pose.txt --preset front --size 900x1200 || exit /b 1
fc /b %OUT%\shots\front_nophys.png %OUT%\shots\pose_p0_rest_nophys.png >nul || (echo FAIL  the rest pose file does not give the unposed picture without physics & exit /b 1)
echo PASS  pose_p0_rest_nophys.png is byte-identical to the unposed front_nophys.png (physics off)
.\%OUT%\robin_view.exe --capture %OUT%\shots\demo_t1.png --demo --time 1.0 --preset front --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\demo_t3.png --demo --time 3.0 --preset three_quarter --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture %OUT%\shots\demo_t3.29_blink.png --demo --time 3.29 --preset face --size 600x800 || exit /b 1

echo [%time%] check 7/14 window: the moving test (--demo), 300 frames, with physics
.\%OUT%\robin_view.exe --demo --frames 300 || exit /b 1

echo [%time%] check 8/14 physics: known answers, the five motions, 60 s at rest, 30 s of --demo, determinism, timing
.\%OUT%\rv_phystest.exe --rig full --motions %MOTIONS% || exit /b 1

echo [%time%] check 9/14 rv_motiondump: the five test motions into %OUT%\motiondumps\ (and without physics into %OUT%\motiondumps\nophys\)
if exist %OUT%\motiondumps rmdir /s /q %OUT%\motiondumps
for %%M in (m0_settle m1_shift m2_turn m3_crouch m4_headshake) do (
    .\%OUT%\rv_motiondump.exe --motion %MOTIONS%\%%M.motion.txt --out-dir %OUT%\motiondumps || exit /b 1
    .\%OUT%\rv_motiondump.exe --motion %MOTIONS%\%%M.motion.txt --out-dir %OUT%\motiondumps\nophys --no-physics --quiet || exit /b 1
)
.\%OUT%\rv_motiondump.exe --motion %MOTIONS%\m1_shift.motion.txt --out-dir %OUT%\motiondumps\again --quiet || exit /b 1
for %%F in (%OUT%\motiondumps\again\*.bones.txt) do (
    fc /b %%F %OUT%\motiondumps\%%~nxF >nul || (echo FAIL  rv_motiondump %%~nxF differs run to run & exit /b 1)
)
echo PASS  rv_motiondump gives byte-identical m1_shift dumps run to run
.\%OUT%\rv_motiondump.exe --motion %MOTIONS%\m1_shift.motion.txt --out-dir %OUT%\motiondumps\wings --model wings --quiet || exit /b 1
.\%OUT%\rv_motiondump.exe --motion %OUT%\motiondumps\no-such.motion.txt --out-dir %OUT%\motiondumps\none --quiet 2>nul
if not errorlevel 1 (
    echo FAIL  rv_motiondump accepted a motion file that does not exist
    exit /b 1
)
echo PASS  rv_motiondump refuses a missing motion file (exit code not 0)

echo [%time%] check 10/14 sequence capture determinism: 1 s of m1_shift at 30 fps, twice
if exist %OUT%\seq rmdir /s /q %OUT%\seq
.\%OUT%\robin_view.exe --capture-seq %OUT%\seq\a --motion %MOTIONS%\m1_shift.motion.txt --seconds 1 --fps 30 --preset front --size 300x400 --ssaa 1 || exit /b 1
.\%OUT%\robin_view.exe --capture-seq %OUT%\seq\b --motion %MOTIONS%\m1_shift.motion.txt --seconds 1 --fps 30 --preset front --size 300x400 --ssaa 1 || exit /b 1
for %%F in (%OUT%\seq\a\*.png) do (
    fc /b %%F %OUT%\seq\b\%%~nxF >nul || (echo FAIL  sequence frame %%~nxF differs run to run & exit /b 1)
)
echo PASS  the two 31-frame sequences are byte-identical frame by frame

echo [%time%] check 11/14 frames of each test motion (600x800, one per second) in %OUT%\shots\motion_*\
.\%OUT%\robin_view.exe --capture-seq %OUT%\shots\motion_m0_settle --motion %MOTIONS%\m0_settle.motion.txt --seconds 5 --fps 1 --preset three_quarter --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture-seq %OUT%\shots\motion_m1_shift --motion %MOTIONS%\m1_shift.motion.txt --seconds 5 --fps 1 --preset front --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture-seq %OUT%\shots\motion_m2_turn --motion %MOTIONS%\m2_turn.motion.txt --seconds 6 --fps 1 --preset three_quarter --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture-seq %OUT%\shots\motion_m3_crouch --motion %MOTIONS%\m3_crouch.motion.txt --seconds 6 --fps 1 --preset side --size 600x800 || exit /b 1
.\%OUT%\robin_view.exe --capture-seq %OUT%\shots\motion_m4_headshake --motion %MOTIONS%\m4_headshake.motion.txt --seconds 4 --fps 1 --preset back --size 600x800 || exit /b 1

echo [%time%] check 12/14 rv_alivedump: 120 s of Robin alive with physics into %OUT%\alive\, determinism, two seeds
if exist %OUT%\alive rmdir /s /q %OUT%\alive
mkdir %OUT%\alive
.\%OUT%\rv_alivedump.exe --seconds 120 --seed 1 --out %OUT%\alive\seed1.csv || exit /b 1
.\%OUT%\rv_alivedump.exe --seconds 120 --seed 1 --out %OUT%\alive\seed1_again.csv --quiet || exit /b 1
fc /b %OUT%\alive\seed1.csv %OUT%\alive\seed1_again.csv >nul || (echo FAIL  rv_alivedump seed 1 differs run to run & exit /b 1)
echo PASS  rv_alivedump: seed 1 twice gives byte-identical CSV files (120 s, 14401 rows)
.\%OUT%\rv_alivedump.exe --seconds 20 --seed 2 --out %OUT%\alive\seed2.csv --quiet || exit /b 1
.\%OUT%\rv_alivedump.exe --seconds 20 --seed 1 --out %OUT%\alive\seed1_20s.csv --quiet || exit /b 1
fc /b %OUT%\alive\seed1_20s.csv %OUT%\alive\seed2.csv >nul
if not errorlevel 1 (
    echo FAIL  rv_alivedump seeds 1 and 2 give the same CSV
    exit /b 1
)
echo PASS  rv_alivedump: seeds 1 and 2 give different motion
.\%OUT%\rv_alivedump.exe --seconds 6 --seed 3 --act twirl@0.5 --act wave@3.5 --look 8,16,-40 --out %OUT%\alive\acts.csv || exit /b 1
.\%OUT%\rv_alivedump.exe --seconds 5 --seed 1 --act nosuch@1 --out %OUT%\alive\bad.csv --quiet 2>nul
if not errorlevel 1 (
    echo FAIL  rv_alivedump accepted an unknown action
    exit /b 1
)
echo PASS  rv_alivedump refuses an unknown action (exit code not 0)

echo [%time%] check 13/14 Robin alive sequence capture determinism: 2 s with a jump at 15 fps, twice
if exist %OUT%\seq_alive rmdir /s /q %OUT%\seq_alive
.\%OUT%\robin_view.exe --capture-seq %OUT%\seq_alive\a --alive --act jump@0.3 --seconds 2 --fps 15 --preset front --size 300x400 --ssaa 1 || exit /b 1
.\%OUT%\robin_view.exe --capture-seq %OUT%\seq_alive\b --alive --act jump@0.3 --seconds 2 --fps 15 --preset front --size 300x400 --ssaa 1 || exit /b 1
for %%F in (%OUT%\seq_alive\a\*.png) do (
    fc /b %%F %OUT%\seq_alive\b\%%~nxF >nul || (echo FAIL  alive sequence frame %%~nxF differs run to run & exit /b 1)
)
echo PASS  the two 31-frame alive sequences are byte-identical frame by frame
.\%OUT%\robin_view.exe --capture-seq %OUT%\seq_alive\seed2 --alive --seed 2 --act jump@0.3 --seconds 2 --fps 15 --preset front --size 300x400 --ssaa 1 || exit /b 1
fc /b %OUT%\seq_alive\a\frame_00015.png %OUT%\seq_alive\seed2\frame_00015.png >nul
if not errorlevel 1 (
    echo FAIL  alive seeds 1 and 2 give the same frame
    exit /b 1
)
echo PASS  alive seeds 1 and 2 give different frames

echo [%time%] check 14/14 frames of Robin alive in %OUT%\shots\alive_*\ (600x800; each action, front and three-quarter; the face)
for %%A in (hop jump twirl turn lookback wave peace cheeks armup lean) do (
    .\%OUT%\robin_view.exe --capture-seq %OUT%\shots\alive_%%A_front --alive --act %%A@0.5 --seconds 3 --fps 4 --preset front --size 600x800 || exit /b 1
    .\%OUT%\robin_view.exe --capture-seq %OUT%\shots\alive_%%A_34 --alive --act %%A@0.5 --seconds 3 --fps 4 --preset three_quarter --look 0,10.393,-44.867 --size 600x800 || exit /b 1
)
.\%OUT%\robin_view.exe --capture-seq %OUT%\shots\alive_face --alive --seconds 20 --fps 1 --eye 0,17.7,-6 --target 0,17.6,0 --size 480x480 || exit /b 1

:done
echo [%time%] build_view: done, exit code 0
exit /b 0

:quick
rem The short loop (README.md, "The short loop"): rebuild what Robin alive runs on, then run the
rem named tests of rv_alivetest. Everything after "quick" goes to rv_alivetest.
set "TESTS="
:quick_args
shift
if "%~1"=="" goto quick_build
set "TESTS=%TESTS% %1"
goto quick_args
:quick_build
for %%D in (pmx core gen render app tests) do if not exist %OUT%\obj\%%D mkdir %OUT%\obj\%%D
echo [%time%] quick 1/4 PMX library (src\) and core library (core\)
del /q %OUT%\obj\pmx\*.obj %OUT%\obj\core\*.obj >nul 2>nul
cl %CFLAGS% /MP /c src\*.c /Fo%OUT%\obj\pmx\ || exit /b 1
lib /nologo /OUT:%OUT%\pmx.lib %OUT%\obj\pmx\*.obj || exit /b 1
cl %CFLAGS% /MP /c core\*.c /Fo%OUT%\obj\core\ || exit /b 1
lib /nologo /OUT:%OUT%\robin_core.lib %OUT%\obj\core\*.obj || exit /b 1
if exist %OUT%\obj\gen.ok (
    echo [%time%] quick 2/4 generated data: compiled by an earlier build, reused
    goto quick_link
)
echo [%time%] quick 2/4 generated data: none compiled yet, compiling it once
del /q %OUT%\obj\gen\*.obj >nul 2>nul
cl %CFLAGS% /MP /c /Igenerated @generated\robin_sources.rsp /Fo%OUT%\obj\gen\ || exit /b 1
> %OUT%\obj\gen.ok echo compiled from generated\
:quick_link
echo [%time%] quick 3/4 rv_alivetest, rv_alivedump and robin_view
cl %CFLAGS% /c /Igenerated tests\rv_alivetest.c /Fo%OUT%\obj\tests\ || exit /b 1
link /nologo %OUT%\obj\tests\rv_alivetest.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_alivetest.exe || exit /b 1
cl %CFLAGS% /c /Igenerated app\rv_alivedump.c /Fo%OUT%\obj\app\ || exit /b 1
link /nologo %OUT%\obj\app\rv_alivedump.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib /OUT:%OUT%\rv_alivedump.exe || exit /b 1
cl %CFLAGS% /MP /c /Irender render\*.c /Fo%OUT%\obj\render\ || exit /b 1
cl %CFLAGS% /c /Irender /Igenerated app\robin_view.c /Fo%OUT%\obj\app\ || exit /b 1
link /nologo %OUT%\obj\app\robin_view.obj %OUT%\obj\render\*.obj %GENOBJ% %OUT%\robin_core.lib %OUT%\pmx.lib user32.lib gdi32.lib opengl32.lib /OUT:%OUT%\robin_view.exe || exit /b 1
if "%TESTS%"=="" (
    echo build_view: quick needs the names of the tests to run, for example: build_view.bat quick actions
    .\%OUT%\rv_alivetest.exe --list
    exit /b 1
)
echo [%time%] quick 4/4 rv_alivetest%TESTS%
.\%OUT%\rv_alivetest.exe%TESTS%
set "RC=%errorlevel%"
echo [%time%] build_view quick: done, exit code %RC%
exit /b %RC%

:clean
if exist build\view rmdir /s /q build\view
echo removed build\view\
exit /b 0
