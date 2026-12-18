@echo off
setlocal
pushd "C:\isaacsim6.0"
call python.bat "%~dp0Run_Forceps.py" %*
popd
endlocal
