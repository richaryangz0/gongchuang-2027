@echo off
setlocal
rem One-click build + test for pi4/Path Planning on WSL Ubuntu-24.04.
rem Non-interactive, CI-ready: process exit code = ctest result.
set "DISTRO=Ubuntu-24.04"
set "PROJ=/mnt/d/gongchuang/pi4/Path Planning"
echo ==== build + ctest on %DISTRO% ====
wsl -d %DISTRO% -- bash -lc "cd '%PROJ%' && rm -rf build-ci && mkdir -p build-ci && cd build-ci && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc) && ctest --output-on-failure"
set "RC=%ERRORLEVEL%"
if "%RC%"=="0" (echo ==== ALL TESTS PASSED ====
) else (echo ==== FAILED, exit code %RC% ====)
exit /b %RC%
