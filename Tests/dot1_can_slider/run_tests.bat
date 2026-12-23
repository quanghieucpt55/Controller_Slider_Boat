@echo off
REM =====================================================================
REM  Kiem thu ngoai tuyen DOT 1 (PC, khong phat CAN ra thiet bi, khong cham phan cung)
REM  - Bien dich MA FIRMWARE THAT: Can_Slider.c, VCU_State.c, modbus_slave_base.c, modbus_msg_handle.c
REM  - HAL/tick gia o Tests\dot1_can_slider\stubs
REM  - So sanh dau vet dieu khien: ban GOC (commit BASE_COMMIT, truoc Dot 1) vs ban SUA
REM  Yeu cau: Visual Studio 2022 Build Tools (cl.exe), git.
REM  Cach chay:  Tests\dot1_can_slider\run_tests.bat
REM =====================================================================
setlocal enableextensions
set "HERE=%~dp0"
pushd "%HERE%..\.."
set "ROOT=%CD%"
set "T=%ROOT%\Tests\dot1_can_slider"
set "B=%T%\build"
set "BASE_COMMIT=c8be971"

set "VCVARS=C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" set "VCVARS=C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
call "%VCVARS%" >nul
if errorlevel 1 ( echo [LOI] khong tim thay vcvars64.bat & popd & exit /b 2 )

if exist "%B%" rmdir /s /q "%B%"
mkdir "%B%\new" "%B%\orig" "%B%\leg" "%B%\tst" "%B%\orig_src" 2>nul

REM ---- trich xuat ma goc tu git (khong sua cay lam viec) ----
git archive --format=tar %BASE_COMMIT% Library_User/Controller_Slider Library_User/VCU_State Library_User/ModbusRTU | tar -x -C "%B%\orig_src"
if errorlevel 1 ( echo [LOI] git archive %BASE_COMMIT% & popd & exit /b 3 )

set "INC_REST=/I "%ROOT%\Library_User\BMS_Jihong" /I "%ROOT%\Library_User\IMD" /I "%ROOT%\Library_User\DriverFaultConfig" /I "%ROOT%\Library_User\Boat\Log" /I "%ROOT%\Library_User\Boat\Frame" /I "%ROOT%\Library_User\GNSS" /I "%ROOT%\Library_User\Network" /I "%ROOT%\Library_User\Network\Sim" /I "%ROOT%\Library_User\Storage" /I "%ROOT%\Library_User\ADS1115" /I "%ROOT%\Core\Inc""
set "INC_NEW=/I "%T%\stubs" /I "%ROOT%\Library_User\Controller_Slider\Inc" /I "%ROOT%\Library_User\VCU_State" /I "%ROOT%\Library_User\ModbusRTU" %INC_REST%"
set "INC_ORIG=/I "%T%\stubs" /I "%B%\orig_src\Library_User\Controller_Slider\Inc" /I "%B%\orig_src\Library_User\VCU_State" /I "%B%\orig_src\Library_User\ModbusRTU" %INC_REST%"
set "CF=/nologo /std:c11 /utf-8 /W3 /wd4996 /wd4244 /wd4267 /D_CRT_SECURE_NO_WARNINGS /FI"%T%\stubs\force_inc.h""

set "FW_NEW="%ROOT%\Library_User\Controller_Slider\Src\Can_Slider.c" "%ROOT%\Library_User\VCU_State\VCU_State.c" "%ROOT%\Library_User\ModbusRTU\modbus_slave_base.c" "%ROOT%\Library_User\ModbusRTU\modbus_msg_handle.c""
set "FW_ORIG="%B%\orig_src\Library_User\Controller_Slider\Src\Can_Slider.c" "%B%\orig_src\Library_User\VCU_State\VCU_State.c" "%B%\orig_src\Library_User\ModbusRTU\modbus_slave_base.c" "%B%\orig_src\Library_User\ModbusRTU\modbus_msg_handle.c""

echo === Bien dich bo test DOT 1 (ma firmware sua) ===
cl %CF% %INC_NEW% /Fo"%B%\tst\\" /Fe"%B%\dot1_tests.exe" "%T%\test_dot1_main.c" "%T%\stubs\fw_deps_stub.c" %FW_NEW% > "%B%\build_tst.log" 2>&1
if errorlevel 1 ( type "%B%\build_tst.log" & echo [LOI] bien dich dot1_tests & popd & exit /b 4 )
echo === Bien dich dau vet dieu khien: ban SUA ===
cl %CF% %INC_NEW% /Fo"%B%\new\\" /Fe"%B%\trace_new.exe" "%T%\trace_main.c" "%T%\control_trace.c" "%T%\stubs\fw_deps_stub.c" %FW_NEW% > "%B%\build_new.log" 2>&1
if errorlevel 1 ( type "%B%\build_new.log" & echo [LOI] bien dich trace_new & popd & exit /b 4 )
echo === Bien dich dau vet dieu khien: ban SUA, CAN_SLIDER_LEGACY_STRICT_VALIDATION=0 ===
cl %CF% /DCAN_SLIDER_LEGACY_STRICT_VALIDATION=0 %INC_NEW% /Fo"%B%\leg\\" /Fe"%B%\trace_legacy0.exe" "%T%\trace_main.c" "%T%\control_trace.c" "%T%\stubs\fw_deps_stub.c" %FW_NEW% > "%B%\build_leg.log" 2>&1
if errorlevel 1 ( type "%B%\build_leg.log" & echo [LOI] bien dich trace_legacy0 & popd & exit /b 4 )
echo === Bien dich dau vet dieu khien: ban GOC (%BASE_COMMIT%) ===
cl %CF% %INC_ORIG% /Fo"%B%\orig\\" /Fe"%B%\trace_orig.exe" "%T%\trace_main.c" "%T%\control_trace.c" "%T%\stubs\fw_deps_stub.c" %FW_ORIG% > "%B%\build_orig.log" 2>&1
if errorlevel 1 ( type "%B%\build_orig.log" & echo [LOI] bien dich trace_orig & popd & exit /b 4 )

echo.
echo === CHAY: kiem thu chuc nang DOT 1 ===
"%B%\dot1_tests.exe" > "%B%\dot1_tests.out"
set "RC_TESTS=%ERRORLEVEL%"
type "%B%\dot1_tests.out"

echo.
echo === SO SANH DAU VET DIEU KHIEN (goc vs sua) ===
"%B%\trace_orig.exe" 0 > "%B%\sc0_orig.txt"
"%B%\trace_new.exe" 0 > "%B%\sc0_new.txt"
"%B%\trace_legacy0.exe" 0 > "%B%\sc0_leg.txt"
"%B%\trace_orig.exe" 1 > "%B%\sc1_orig.txt"
"%B%\trace_new.exe" 1 > "%B%\sc1_new.txt"
"%B%\trace_legacy0.exe" 1 > "%B%\sc1_leg.txt"
set "RC_CMP=0"
fc "%B%\sc0_orig.txt" "%B%\sc0_new.txt" >nul && (echo [OK] Kich ban 0 ^(chay binh thuong, khung hop le^): GOC == SUA, gom ca khung Modbus FC04 0..159 tung byte) || (echo [KHAC] Kich ban 0: GOC != SUA & set "RC_CMP=1")
fc "%B%\sc0_orig.txt" "%B%\sc0_leg.txt" >nul && (echo [OK] Kich ban 0 voi STRICT_VALIDATION=0: GOC == SUA) || (echo [KHAC] Kich ban 0 STRICT=0 & set "RC_CMP=1")
fc "%B%\sc1_orig.txt" "%B%\sc1_leg.txt" >nul && (echo [OK] Kich ban 1 ^(khung 0x180 DLC=4 hong^) voi STRICT_VALIDATION=0: GOC == SUA) || (echo [KHAC] Kich ban 1 STRICT=0 & set "RC_CMP=1")
fc "%B%\sc1_orig.txt" "%B%\sc1_new.txt" >nul && (echo [THONG TIN] Kich ban 1 STRICT=1: GOC == SUA) || (echo [THONG TIN] Kich ban 1 STRICT=1 KHAC GOC theo thiet ke ^(khung hong khong con nuoi last_rx_tick -^> driver_can_lost^): xem %B%\sc1_*.txt)
findstr /C:"tx=" "%B%\sc0_new.txt" | findstr /V /C:"tx=0" >nul && (echo [LOI] co khung CAN TX tu VCU & set "RC_CMP=1") || echo [OK] So khung CAN TX do VCU phat = 0 ^(ban sua, kich ban 0^)

popd
if not "%RC_TESTS%"=="0" exit /b 1
if not "%RC_CMP%"=="0" exit /b 1
echo.
echo TAT CA KIEM THU DAT.
exit /b 0
