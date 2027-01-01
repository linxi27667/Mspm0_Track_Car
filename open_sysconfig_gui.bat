@echo off
setlocal
rem Launch TI SysConfig GUI for TI_moban.syscfg (override via SYSCONFIG_DIR / MSPM0_SDK_ROOT env vars).
if not defined SYSCONFIG_DIR set "SYSCONFIG_DIR=C:\ti\sysconfig"
if not defined MSPM0_SDK_ROOT set "MSPM0_SDK_ROOT=C:\ti\mspm0_sdk_1_30_00_03"
set "SDK_ROOT=%MSPM0_SDK_ROOT%"
set "SYSCFG_FILE=%~dp0TI_moban.syscfg"

if not exist "%SYSCONFIG_DIR%\nw\nw.exe" (
    echo [ERROR] SysConfig GUI not found: %SYSCONFIG_DIR%
    pause
    exit /b 2
)
if not exist "%SYSCFG_FILE%" (
    echo [ERROR] Config not found: %SYSCFG_FILE%
    pause
    exit /b 3
)

rem Let the fixed .syscfg path supply its complete embedded @cliArgs.
start "" "%SYSCONFIG_DIR%\nw\nw.exe" "%SYSCONFIG_DIR%" --compiler keil -s "%SDK_ROOT%\.metadata\product.json" "%SYSCFG_FILE%"
endlocal
