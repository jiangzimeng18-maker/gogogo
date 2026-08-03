@echo off
chcp 65001 >nul
setlocal EnableExtensions
set "SCRIPT_DIR=%~dp0"
set "DEPLOY_SCRIPT=%SCRIPT_DIR%internal\deploy_workspace.ps1"
set "JOBS=auto"
set "COPY_ONLY=0"
set "WITH_MAP=0"
set "KEEP_ROUTE=0"

if not exist "%DEPLOY_SCRIPT%" (
  echo ERROR: internal deployment helper is missing.
  exit /b 1
)
:parse
if "%~1"=="" goto :execute
if /I "%~1"=="-h" goto :help
if /I "%~1"=="--help" goto :help
if /I "%~1"=="--copy-only" (
  set "COPY_ONLY=1"
  shift
  goto :parse
)
if /I "%~1"=="--with-map" (
  set "WITH_MAP=1"
  shift
  goto :parse
)
if /I "%~1"=="--keep-route" (
  set "KEEP_ROUTE=1"
  shift
  goto :parse
)
if /I "%~1"=="--jobs" (
  if "%~2"=="" (
    echo ERROR: --jobs needs auto or a positive integer.
    exit /b 1
  )
  set "JOBS=%~2"
  shift
  shift
  goto :validate_jobs
)
echo ERROR: unknown option %~1
goto :help_error

:validate_jobs
if /I "%JOBS%"=="auto" goto :parse
echo(%JOBS%| findstr /R "^[1-9][0-9]*$" >nul
if errorlevel 1 (
  echo ERROR: --jobs only accepts auto or a positive integer.
  exit /b 1
)
goto :parse

:execute
where pwsh.exe >nul 2>&1
if errorlevel 1 (
  echo ERROR: PowerShell 7 ^(pwsh.exe^) is required.
  exit /b 1
)
set "DEPLOY_ARGS=-Scope Full"
if "%COPY_ONLY%"=="0" set "DEPLOY_ARGS=%DEPLOY_ARGS% -Build -Jobs %JOBS%"
if "%WITH_MAP%"=="1" (
  set "DEPLOY_ARGS=%DEPLOY_ARGS% -AllowMapOverwrite"
) else (
  set "DEPLOY_ARGS=%DEPLOY_ARGS% -PreserveRemoteMaps"
)
if "%KEEP_ROUTE%"=="1" set "DEPLOY_ARGS=%DEPLOY_ARGS% -PreserveRemoteRoute"

pwsh -NoLogo -NoProfile -File "%DEPLOY_SCRIPT%" %DEPLOY_ARGS%
exit /b %ERRORLEVEL%

:help
echo Usage: flash_robot.bat [options]
echo.
echo   no options               deploy, build, and preserve robot maps
echo   --jobs auto^|N           build parallelism; default auto
echo   --copy-only              deploy without building
echo   --keep-route             preserve the route edited on the robot
echo   --with-map               explicitly overwrite robot maps
echo   -h, --help               show this help
echo.
echo Transaction lock, build lock, hashes, logs, and rollback stay enabled.
exit /b 0

:help_error
call :help
exit /b 1
