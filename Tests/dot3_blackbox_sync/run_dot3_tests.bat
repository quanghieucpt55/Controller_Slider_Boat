@echo off
REM =====================================================================
REM  Kiem thu don vi tren PC: VCU DOT 3 - Hop den SD Card va Dong bo 4G/MQTT
REM  Bien dich truc tiep ma firmware that:
REM    event_sync.c, boat_frame.c, mqtt_publish.c, mqtt_funtion.c,
REM    modbus_slave_base.c, modbus_msg_handle.c, Can_Slider.c, VCU_State.c,
REM    trip_manager.c, gps_rmc.c
REM =====================================================================
setlocal enableextensions
set "HERE=%~dp0"
pushd "%HERE%..\.."
set "ROOT=%CD%"
set "T=%ROOT%\Tests\dot3_blackbox_sync"
set "ST=%ROOT%\Tests\dot1_can_slider\stubs"
set "B=%T%\build"

set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
call "%VCVARS%" >nul
if errorlevel 1 ( echo [LOI] khong tim thay vcvars64.bat & popd & exit /b 2 )

if exist "%B%" rmdir /s /q "%B%"
mkdir "%B%" 2>nul

set "INC=/I "%ST%" /I "%ROOT%\Core\Inc" /I "%ROOT%\Library_User\Controller_Slider\Inc" /I "%ROOT%\Library_User\VCU_State" /I "%ROOT%\Library_User\ModbusRTU" /I "%ROOT%\Library_User\BMS_Jihong" /I "%ROOT%\Library_User\IMD" /I "%ROOT%\Library_User\DriverFaultConfig" /I "%ROOT%\Library_User\Boat\Log" /I "%ROOT%\Library_User\Boat\Frame" /I "%ROOT%\Library_User\GNSS" /I "%ROOT%\Library_User\Network" /I "%ROOT%\Library_User\Network\Sim" /I "%ROOT%\Library_User\Network\Mqtt" /I "%ROOT%\Library_User\Storage" /I "%ROOT%\Library_User\ADS1115""
set "CF=/nologo /std:c11 /utf-8 /W3 /wd4996 /wd4244 /wd4267 /D_CRT_SECURE_NO_WARNINGS /FI"%ST%\force_inc.h""

set "FW="%ROOT%\Library_User\Boat\Log\event_sync.c" "%ROOT%\Library_User\Boat\Frame\boat_frame.c" "%ROOT%\Library_User\Network\Mqtt\mqtt_publish.c" "%ROOT%\Library_User\Network\Mqtt\mqtt_funtion.c" "%ROOT%\Library_User\GNSS\gps_rmc.c" "%ROOT%\Library_User\Boat\Log\trip_manager.c" "%ROOT%\Library_User\Controller_Slider\Src\Can_Slider.c" "%ROOT%\Library_User\VCU_State\VCU_State.c" "%ROOT%\Library_User\ModbusRTU\modbus_slave_base.c" "%ROOT%\Library_User\ModbusRTU\modbus_msg_handle.c""

echo === Bien dich bo test VCU DOT 3 (01..10) ===
cl %CF% %INC% /Fo"%B%\\" /Fe"%B%\dot3_tests.exe" "%T%\test_dot3_main.c" "%T%\stubs_dot3.c" %FW% > "%B%\build.log" 2>&1
if errorlevel 1 (
    type "%B%\build.log"
    echo [LOI] bien dich dot3_tests
    popd
    exit /b 4
)
type "%B%\build.log"

echo.
echo === CHAY: bo test VCU DOT 3 (01..10) ===
"%B%\dot3_tests.exe"
set "RC=%ERRORLEVEL%"
popd
exit /b %RC%
