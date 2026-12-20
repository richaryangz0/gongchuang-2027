@echo off
setlocal
pushd "%~dp0..\.." || exit /b 1
set "session=%~1"
if not defined session set "session=.local\review"
set "seconds=%~2"
if not defined seconds set "seconds=0"
echo Loading 3D replay and camera index...
python -X utf8 -u pi4\sim\viewer.py --replay "%session%" --at "%seconds%"
set "result=%errorlevel%"
popd
if not "%result%"=="0" pause
exit /b %result%
