@echo off
setlocal
if not defined ISAACSIM_PATH set "ISAACSIM_PATH=%USERPROFILE%\isaacsim5.0"
if not exist "%ISAACSIM_PATH%\python.bat" (
  echo Set ISAACSIM_PATH to your extracted Isaac Sim 5.0 folder, then try again.
  pause
  exit /b 1
)
pushd "%ISAACSIM_PATH%" || exit /b 1
call "%ISAACSIM_PATH%\python.bat" "%~dp0OpenArm_Bare_QP.py" %*
set "rc=%errorlevel%"
popd
if not "%rc%"=="0" pause
exit /b %rc%
