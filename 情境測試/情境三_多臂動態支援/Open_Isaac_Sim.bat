@echo off
setlocal EnableExtensions DisableDelayedExpansion

if not defined ISAAC_SIM_ROOT set "ISAAC_SIM_ROOT=C:\isaac-sim"
if not defined SCENE_TEST_ASSETS_ROOT set "SCENE_TEST_ASSETS_ROOT=C:\isaacsim_assets\Assets\Isaac\5.1"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"

if not exist "%ISAAC_SIM_ROOT%\python.bat" (
    echo Isaac Sim was not found at "%ISAAC_SIM_ROOT%\python.bat".
    goto :failed
)

pushd "%ISAAC_SIM_ROOT%" || goto :failed
call "%ISAAC_SIM_ROOT%\python.bat" "%~dp0open_scene.py" --portable-root "%LOCALAPPDATA%\IsaacSceneTest" --/app/vulkan=false %*
set "SCENE_TEST_EXIT=%ERRORLEVEL%"
popd
if "%SCENE_TEST_EXIT%"=="0" exit /b 0
echo Isaac Sim exited with code %SCENE_TEST_EXIT%. See the error above.
if "%~1"=="" pause
exit /b %SCENE_TEST_EXIT%

:failed
if "%~1"=="" pause
exit /b 1
