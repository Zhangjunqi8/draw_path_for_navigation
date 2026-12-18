@echo off
setlocal

rem Run this file from an activated pixi environment:
rem   cd /d C:\pixi_ws
rem   pixi run scripts\run_windows_pixi.bat
rem The first argument may override the merged overlay install directory.

if "%~1"=="" (
  set "DRAW_PATH_INSTALL=C:\pixi_ws\install_draw_path_test"
) else (
  set "DRAW_PATH_INSTALL=%~1"
)

if not exist "%DRAW_PATH_INSTALL%\local_setup.bat" (
  echo draw_path overlay was not found at %DRAW_PATH_INSTALL%
  echo Build it first or pass the merged install directory as argument 1.
  exit /b 1
)

call "%DRAW_PATH_INSTALL%\local_setup.bat"
if errorlevel 1 exit /b 1

rem This workstation's CycloneDDS interface restriction did not discover
rem services reliably on the WLAN adapter. Fast DDS works for local GUI testing.
set "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
if "%ROS_DOMAIN_ID%"=="" set "ROS_DOMAIN_ID=77"

ros2 launch draw_path draw_path.launch.py
