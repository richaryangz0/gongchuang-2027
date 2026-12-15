@echo off
setlocal
pushd "%~dp0..\.." || exit /b 1
set "session=%~1"
if not defined session set "session=.local\review"
python -u pi4\sim\viewer.py --replay "%session%"
set "result=%errorlevel%"
popd
if not "%result%"=="0" pause
exit /b %result%
