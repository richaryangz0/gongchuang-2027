@echo off
setlocal
pushd "%~dp0..\.." || exit /b 1
python -u pi4\sim\viewer.py --match --zone 1 --speed 2 %*
set "result=%errorlevel%"
popd
if not "%result%"=="0" pause
exit /b %result%
