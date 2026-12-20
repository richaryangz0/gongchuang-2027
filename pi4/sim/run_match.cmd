@echo off
setlocal
pushd "%~dp0..\.." || exit /b 1
echo Loading 3D match setup...
python -X utf8 -u pi4\sim\viewer.py --match --zone 1 --speed 1 --field-1219 %*
set "result=%errorlevel%"
popd
if not "%result%"=="0" pause
exit /b %result%
