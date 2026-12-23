@echo off
REM =====================================================================
REM  Kiem thu don vi tren PC: Quan ly hanh trinh & loc troi GPS (nhom 01..09)
REM  Bien dich truc tiep ma firmware that:
REM    gps_rmc.c, trip_manager.c, modbus_slave_base.c, modbus_msg_handle.c,
REM    Can_Slider.c, VCU_State.c
REM =====================================================================
setlocal enableextensions
set "HERE=%~dp0"
pushd "%HERE%..\.."
set "ROOT=%CD%"
set "T=%ROOT%\Tests\trip_gps"
set "ST=%ROOT%\Tests\dot1_can_slider\stubs"
set "B=%T%\build"

set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" set "VCVARS=C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
call "%VCVARS%" >nul
if errorlevel 1 ( echo [LOI] khong tim thay vcvars64.bat & popd & exit /b 2 )

if exist "%B%" rmdir /s /q "%B%"
mkdir "%B%" 2>nul

set "INC=/I "%ST%" /I "%ROOT%\Library_User\Controller_Slider\Inc" /I "%ROOT%\Library_User\VCU_State" /I "%ROOT%\Library_User\ModbusRTU" /I "%ROOT%\Library_User\BMS_Jihong" /I "%ROOT%\Library_User\IMD" /I "%ROOT%\Library_User\DriverFaultConfig" /I "%ROOT%\Library_User\Boat\Log" /I "%ROOT%\Library_User\Boat\Frame" /I "%ROOT%\Library_User\GNSS" /I "%ROOT%\Library_User\Network" /I "%ROOT%\Library_User\Network\Sim" /I "%ROOT%\Library_User\Storage" /I "%ROOT%\Library_User\ADS1115" /I "%ROOT%\Core\Inc""
set "CF=/nologo /std:c11 /utf-8 /W3 /wd4996 /wd4244 /wd4267 /D_CRT_SECURE_NO_WARNINGS /FI"%ST%\force_inc.h""

set "FW="%ROOT%\Library_User\GNSS\gps_rmc.c" "%ROOT%\Library_User\Boat\Log\trip_manager.c" "%ROOT%\Library_User\Controller_Slider\Src\Can_Slider.c" "%ROOT%\Library_User\VCU_State\VCU_State.c" "%ROOT%\Library_User\ModbusRTU\modbus_slave_base.c" "%ROOT%\Library_User\ModbusRTU\modbus_msg_handle.c""

echo === Bien dich bo test HANH TRINH GPS (01..09) ===
cl %CF% %INC% /Fo"%B%\\" /Fe"%B%\trip_tests.exe" "%T%\test_trip_main.c" "%T%\stubs_trip.c" %FW% > "%B%\build.log" 2>&1
if errorlevel 1 (
    type "%B%\build.log"
    echo [LOI] bien dich trip_tests
    popd
    exit /b 4
)
type "%B%\build.log"

echo.
echo === CHAY: bo test HANH TRINH GPS (01..09) ===
"%B%\trip_tests.exe"
set "RC=%ERRORLEVEL%"
popd
exit /b %RC%
