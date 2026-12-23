# Đợt 1 — Tay ga, chiều chạy, độ mới dữ liệu & truy vết sự cố (VCU Controller_Slider)

Phạm vi: **chỉ quan sát** dữ liệu Driver SDJ-15KW-9655 phát trên **CAN1 (`PD0` RX / `PD1` TX)**. Không phát lệnh ga/chiều từ VCU, không thêm ADC/GPIO, không bật `Can_Vcu_Send_Slider()`, không đổi logic khóa điện 2 nấc / liên động ga / rơ-le.

Cấu hình bus hiện tại (đã đối chiếu `main.c`, `stm32f4xx_hal_msp.c`, `stm32f4xx_it.c`): **Driver = CAN1 (`PD0/PD1`, FIFO0, filter bank 0)**, **BMS Jikong = CAN2 (`PB5/PB6`, FIFO1, filter bank 14)**, cả hai 250 kbps (prescaler 12, BS1 11TQ, BS2 2TQ). Các tham chiếu CAN1/CAN2 theo cấu hình cũ còn sót trong *comment* (`VCU_State.c`, `jikong_can.h`) đã sửa; `Controller_Slider.ioc` vẫn là bản sinh cũ (chỉ có CAN1, chưa khai CAN2/swap) — không tái sinh CubeMX, code thực tế dùng `main.c`.

## 1. Luồng dữ liệu thực tế

```
Driver (0x180+ID, 0x280+ID) --CAN1/FIFO0--> HAL_CAN_RxFifo0MsgPendingCallback (ISR, ngắn)
   └─ Can_Slider_Process: kiểm HAL_OK / bus / IDE / RTR / ID / DLC
        ├─ parser CŨ (Can_Slider_1/2_Process -> can_slider.*, last_rx_tick)  => VCU_State.c dùng cho ĐIỀU KHIỂN
        └─ lớp QUAN SÁT (can_slider_diag: theo dõi riêng từng ID, mẫu thô/mẫu tốt, bộ đếm lỗi)
main loop: BoatEventUpdate -> Dot1_CanSliderObserveTask -> Can_Slider_DiagnosticTask
        ├─ Can_Slider_CaptureSnapshot (vùng găng ngắn, 1 lần)  ── Modbus FC04 160..183 (cùng 1 bản chụp)
        ├─ can_slider_evt_log  (64 sự kiện, RAM)  ── EVENTS.CSV trên thẻ SD (không EEPROM, không khung MQTT)
        └─ can_slider_trace    (64 mẫu x 100 ms, RAM, đóng băng sau sự cố)
```

**Trả lời 3 câu hỏi Đợt 1**

1. *VCU lấy ga và chiều chạy từ đâu?* Driver nhận ga/cần số trực tiếp (J2.16/J2.22/J2.33). VCU chỉ **nghe**: ga = `0x280+ID` d[5] (`thr_Val`, 0..255 **thô**), chiều = `0x180+ID` d[0] (forward) / d[1] (reverse). Đây là giá trị driver *báo*, chưa phải đo cơ khí độc lập; không đổi sang %.
2. *Mất riêng `0x280` thì màn hình biết bằng cách nào?* Khối mới: `3x164 = 2` (quá hạn), `3x165` = tuổi ms, `3x167 = 0xFFFF` (ga không xác định, **không phải 0**), `3x166` bit4 = 0, bit15 (mất bất thường) = 1 khi đang chạy; mẫu ga tốt cuối ở `3x168`. HMI cũ chưa đọc cờ nên các thanh ghi cũ (`3x104`, `3x105`…) vẫn hiện như trước.
3. *Còn đường điều khiển nào dùng dữ liệu cũ không?* Có — xem mục 9.

## 2. Bảng tín hiệu (rút gọn)

| Tín hiệu | Nguồn vật lý / bản tin | Hướng | Loại | Biến / thanh ghi | Đơn vị | Timeout / ghi chú | Thiếu |
|---|---|---|---|---|---|---|---|
| Khóa điện Nấc 1 | Opto PC817 `PA5` (Digital_Input_5), active-LOW, chống dội 20 ms | VCU vào | Tín hiệu thật | `vcu_ctx.level1_active`, `3x172` b4 | bool | — (cấp YPC + KSI) | — |
| Khóa điện Nấc 2 | Opto PC817 `PA4` (Digital_Input_6), Nấc 1 giữ khi sang Nấc 2 | VCU vào | Tín hiệu thật | `vcu_ctx.level2_active`, `3x172` b5 | bool | đóng contactor khi Nấc 1 ≥ 3 s | — |
| Ga | CAN `0x280+ID` d[5] | Driver → VCU | Driver *báo* | `can_slider.slider_2.thr_Val`, `3x167/168` | raw 0..255 | giám sát 500 ms (tạm) | thang đo, giá trị tối đa, chu kỳ thực |
| Cần số (chiều) | CAN `0x180+ID` d[0], d[1] | Driver → VCU | Driver *báo* | `can_slider.motor_direc` (cũ), `3x104` (cũ), `3x169/170` (mới) | N/T/L/xung đột | giám sát 500 ms (tạm) | — |
| Brake (J2.24) | CAN `0x180+ID` d[2] = phản hồi Brake driver báo | Driver → VCU | Driver *báo* | `3x171` | 0/1 | khác lệnh PE4 | phản hồi điện áp chân thật |
| Lệnh disable motor | Rơ-le 4 `PE4` (cấp 12 V dùng chung cần số) | VCU ra | **Lệnh xuất** | `vcu_ctx.outputs.disable_motor`, `3x172` b2 | bool | không có phản hồi tiếp điểm | tiếp điểm/điện áp chân/enable |
| Contactor chính | Rơ-le 6 `PE2` | VCU ra | **Lệnh xuất** | `outputs.contactor_on`, `3x172` b1 | bool | không có tiếp điểm phụ | tiếp điểm phụ contactor |
| Nguồn màn hình YPC | Rơ-le 5 `PE3` | VCU ra | **Lệnh xuất** | `outputs.ypc_on`, `3x172` b0 | bool | — | — |
| Dừng khẩn | Chưa thấy ngõ vào dừng khẩn riêng được đọc trong `VCU_State.c` | — | — | — | — | — | xác nhận phần cứng |
| IMD | ADS1115 (I2C1 `PB8/PB9`) + EN_POS/EN_NEG `PC10/PC11` | VCU vào/ra | Đo | `3x87..95`, `3x124..128`, coil 60/81 | kΩ, mV | — | **không đụng ở Đợt 1** |
| BMS | CAN2 `PB5/PB6` | BMS → VCU | BMS báo | `bms.*`, `3x32..85` | V, A, % | 10 s | profile/pin (Đợt 2) |
| Driver V/I DC | CAN `0x280+ID` d[0..3] | Driver → VCU | Driver báo | `3x102/103` | 0,1 V / 0,1 A | dấu/offset dòng chưa xác minh | tài liệu CAN |
| GPS | USART3 `PB10/PB11` DMA, `PE15` reset | GPS → VCU | NMEA | `3x130..136`, `3x141` | — | 5 s | (Đợt 2) |
| 4G/MQTT | USART6 `PC6/PC7`, `PD15` nguồn | hai chiều | AT/MQTT | `3x140` | — | — | (Đợt 3) |
| MPPT | Chưa có trong firmware | — | — | — | — | — | (Đợt 2) |
| Nguồn phụ 12 V, đèn, còi | Chưa thấy kênh đo / khai báo trong source | — | — | — | — | — | xác nhận phần cứng |
| LED trạng thái | `PB0` đỏ, `PB1` xanh | VCU ra | Lệnh xuất | `Led_Error` | — | — | — |

## 3. Kiểm tra giao tiếp hai chiều (RX / TX thực sự chạy)

| Nhánh | RX thực sự chạy | TX thực sự chạy | Mục đích TX / ghi chú |
|---|---|---|---|
| CAN1 – Driver | `0x180+ID`, `0x280+ID` (filter ID-list) | **Không**: `Can_Vcu_Send_Slider()` chỉ định nghĩa, lời gọi trong `VCU_State.c` đang comment | Driver chỉ phát quảng bá; khoảng trống: chưa có bằng chứng bản tin ứng dụng VCU→Driver |
| CAN2 – BMS | mọi ID (filter mask 0, FIFO1) | **Không**: `BMS_Jikong_RequestControl()` không được gọi | BMS chỉ phát; CAN ACK phần cứng **không** tính là bản tin ứng dụng |
| USART2 – YPC (RS485) | yêu cầu Modbus RTU Slave ID 1 (9600 8N1) | **Có**, trả lời FC01/03/04/05/06/15/16 | Phản hồi HMI. Chưa thấy chân DE/RE trong code (cần xác nhận mạch) |
| USART3 – GPS | NMEA (DMA circular) | chưa xác minh luồng lệnh cấu hình runtime | — |
| USART6 – SIM 4G | AT/MQTT | **Có** | AT + MQTT publish/ping (Đợt 3 sẽ rà soát) |
| I2C1 – ADS1115 | kết quả ADC | **Có** (master, cấu hình/đọc) | Đo IMD |
| Soft-SPI W25Q16, MicroSD; Soft-I2C 24C04; 3-wire DS1302 | dữ liệu | **Có** (master) | Lưu trữ / RTC |

Không bật TX nào để "đủ chỉ tiêu".

## 4. Biến theo dõi trong Live Expressions

| Biểu thức | Ý nghĩa |
|---|---|
| `can_slider_diag.last_snapshot` | Bản chụp gần nhất, được làm mới mỗi vòng lặp chính (và mỗi lần Modbus đọc khối 160..183) |
| `can_slider_diag.ch_180`, `.ch_280` | `state` (0 chưa nhận, 1 hợp lệ, 2 quá hạn, 3 xung đột, 4 nội dung sai), `sticky_frame_age_ms`, `sticky_good_age_ms`, `timeout_ms`, `valid_frame_count`, `bad_dlc_count`, `loss_count`, `last/min/max_period_ms` |
| `can_slider_diag.last_180`, `.good_180`, `.last_280`, `.good_280` | Khung gần nhất (kể cả nội dung hỏng) và mẫu tốt gần nhất |
| `can_slider_diag.rx_err_wrong_bus / _hal / _ide / _rtr / _unknown_id / _dlc`, `rx_rejected_total`, `content_err_total` | Nguyên nhân khung bị loại |
| `can_slider_diag.isr_update_seq`, `.snapshot_seq` | Số thứ tự cập nhật ISR / bản chụp |
| `can_slider_evt_log.events[]`, `.next_seq` | Nhật ký sự kiện (`type` theo `Can_Slider_EvtType_t`) |
| `can_slider_trace.samples[]`, `.count`, `.head`, `.frozen`, `.trigger_reason`, `.trigger_tick`, `.feedback_avail_mask` | Bộ đệm vòng truy vết; ghi `1` vào `.rearm_request` để nạp lại |
| `can_slider`, `vcu_ctx.outputs.*`, `vcu_ctx.inputs.driver_can_lost` | Biến điều khiển cũ (đối chiếu với dữ liệu mới) |

Timeout giám sát tạm: `0x180` = 500 ms, `0x280` = 500 ms (`CAN_SLIDER_180/280_MON_TIMEOUT_DEFAULT_MS`) — **chưa đo chu kỳ thực**, đặt riêng khỏi tham số bảo vệ `DRIVER_CAN_LOST_TIMEOUT_MS = 2000`. Khi có Driver thật, đọc `ch_180.last_period_ms / min_period_ms / max_period_ms` để chốt, rồi chỉnh bằng `Can_Slider_SetMonitorTimeouts()`.

## 5. Modbus Poll — khối chỉ đọc FC04 `160..183` (Slave `1`, 9600 8N1)

Modbus Poll: Function `04 Read Input Registers`, **Address 160, Quantity 24** (địa chỉ PDU 0-based). Địa chỉ cũ (`0..144`, holding `150..172`, coil `0..81`, IMD `87..95`, `124..128`) giữ nguyên. `SIZE_INPUT_REG` tăng 160 → 192 (các ô 184..191 luôn bằng 0).

| Offset | Hằng số `ADR_INPUT_D1_*` | Kiểu / hệ số | Quy ước mất dữ liệu |
|---|---|---|---|
| 160 / 161 | `SNAP_SEQ_HI/LO` | u32 (word cao trước), +1 mỗi lần đọc | — |
| 162 | `CH180_STATE` | 0 chưa nhận, 1 hợp lệ, 2 quá hạn, 3 xung đột, 4 nội dung sai | — |
| 163 | `CH180_AGE_MS` | ms, tuổi khung `0x180` | `0xFFFF` = chưa nhận hoặc >65535 |
| 164 / 165 | `CH280_STATE` / `CH280_AGE_MS` | như trên cho `0x280` | |
| 166 | `QUALITY_FLAGS` | bitmask `SLIDER_QF_*` | |
| 167 | `THR_RAW` | ga **thô** 0..255, **không phải %** | `0xFFFF` |
| 168 | `THR_LAST_GOOD` | ga thô của mẫu tốt gần nhất | `0xFFFF` chưa có |
| 169 | `DIR_STATE` | 0 N, 1 Tiến, 2 Lùi, 3 Xung đột (1,1), 4 Ngoài miền | `0xFFFF` mất `0x180` |
| 170 | `RAW_FWD_REV` | `(forward<<8)\|reverse` thô | `0xFFFF` |
| 171 | `BRAKE_FB_STATE` | Brake driver báo J2.24: 0 hết yêu cầu khóa, 1 yêu cầu khóa, 2 ngoài miền | `0xFFFF` |
| 172 | `VCU_CMD_STATUS` | **LỆNH** VCU (xem bên dưới) | — |
| 173 | `DRV_RAW_ERR` | mã lỗi thô `d[7]` | `0xFFFF` |
| 174 | `DRV_ERR_CLASS` | 0 không lỗi, 1 mã đã biết, **2 mã lạ (không phải "không lỗi")** | `0xFFFF` |
| 175 | `PAIR_SKEW_MS` | lệch thời điểm 0x180/0x280 | `0xFFFF` nếu thiếu 1 nguồn |
| 176 / 177 | `CH180/280_VALID_CNT` | số khung hợp lệ (bão hòa 0xFFFF) | |
| 178 / 179 | `RX_REJECT_CNT` / `CONTENT_ERR_CNT` | khung bị loại / nội dung sai (bão hòa) | |
| 180 / 181 | `CH180/280_PERIOD_MS` | chu kỳ khung gần nhất | `0xFFFF` chưa đủ 2 khung |
| 182 | `EVT_SEQ_LO` | số thứ tự sự kiện mới nhất (16 bit thấp) | |
| 183 | `TRACE_COUNT` | bit0-14 số mẫu trace, bit15 = đã đóng băng | |

`QUALITY_FLAGS`: b0/b3 đã từng nhận 0x180/0x280; b1/b4 còn hạn; b2/b5 nội dung hợp lệ; b6 hai nguồn đồng thời (lệch ≤ 250 ms); b7 chiều hợp lệ (N/T/L); b8 xung đột; b9 ngoài miền; b10 ga hợp lệ; **b11 luôn 0 (chưa có ánh xạ % được xác nhận)**; b12 Brake báo hợp lệ; b13 mã lỗi hợp lệ; b14 mã lỗi lạ; b15 mất liên lạc bất thường (đang chạy mà thiếu 1 nguồn).

`VCU_CMD_STATUS`: b0 lệnh YPC (PE3), b1 lệnh contactor (PE2), b2 lệnh disable_motor (PE4), b3 KSI, b4 Nấc 1, b5 Nấc 2, b6 interlock ga, b8-10 `vcu_state`, b12-13 ngữ cảnh nguồn (0 khóa tắt, 1 contactor chưa đóng, 2 ân hạn khởi động 6 s, 3 đang chạy).

Cách nhận biết dữ liệu cũ: `AGE` tăng dần, `STATE = 2`, cờ FRESH = 0, `SNAP_SEQ` vẫn tăng (chứng tỏ VCU còn trả lời).

## 6. USB–CAN (nghe thụ động)

Chế độ **Listen-Only**, 250 kbps, đấu song song CAN1 (không thêm terminator thừa). Không gửi khung nào. Kỳ vọng: `0x180+ID` (DLC=8) và `0x280+ID` (DLC ≥ 6) định kỳ. So sánh log có mốc thời gian + thao tác (nhấn ga/chọn số) với `3x162..181`.

## 7. Nhật ký sự kiện & log

`can_slider_evt_log` (64 mục, 28 B): `seq`, `tick_ms` (tương đối), `date_time` + `time_quality` (1 = RTC/GPS hợp lệ), `source`, `type`, `power_ctx`, `quality`, `prev_val`, `new_val`. Mất/phục hồi mỗi ID: **đúng 1 sự kiện/lần chuyển**; sự kiện tắt khóa có chủ ý (`power_ctx = 0/1`) và trong ân hạn khởi động (`power_ctx = 2`) được phân biệt với mất bất thường (`power_ctx = 3`).

`EVENTS.CSV` (thẻ SD) nhận: `CAN180/280_LOST|RECOVERED` (value = tuổi ms), `DRV_DIR_CONFLICT`, `DRV_DIR_INVALID`, `DRV_BRAKE_FB`, `DRV_ERR_UNKNOWN|DRV_ERR_CHG`, `VCU_RELAY_CMD`. **Không** ghi EEPROM, **không** đổi khung MQTT 8/350 byte (giới hạn đã biết: `boat_frame.c` byte 266 vẫn đóng `thr_Val*10` — chưa chứng minh là %).

## 8. Truy vết "tăng ga nhưng không chạy, driver không báo lỗi"

`can_slider_trace`: 64 mẫu x 28 B = 1792 B, 1 mẫu/100 ms, chỉ ghi khi khóa bật. Mỗi mẫu: ga thô, RPM, V/I DC thô, nhiệt độ, tuổi 2 nguồn, cờ chất lượng, chiều, brake báo, mã lỗi thô, `vcu_state`, lệnh rơ-le, trạng thái 2 kênh. Kích hoạt khi: ga ≥ 1 + đã chọn số + RPM = 0 + driver không báo lỗi giữ ≥ 1 s; hoặc mất 0x180/0x280 khi đang chạy; xung đột (1,1); mã lỗi thô ≠ 0. Giữ 10..48 mẫu trước + 1 tại kích hoạt + 16 mẫu sau rồi đóng băng. Kênh **không có phản hồi thật**: tiếp điểm contactor, điện áp chân PE4, trạng thái motor-enable riêng (`feedback_avail_mask` bit3..5 = 0). Không suy nguyên nhân từ riêng RPM hay Brake. Khi nhiệt độ/RPM mất dữ liệu mẫu ghi `0xFFFF`/`0xFF` hoặc cờ chất lượng; đọc kèm `ch_states`.

## 9. Kiểm thử ngoại tuyến & chi phí

`Tests\dot1_can_slider\run_tests.bat` (VS2022 Build Tools + git). Biên dịch **mã firmware thật** (`Can_Slider.c`, `VCU_State.c`, `modbus_slave_base.c`, `modbus_msg_handle.c`) với HAL/tick giả; so sánh dấu vết điều khiển giữa commit gốc `c8be971` và bản sửa (kể cả 160 thanh ghi FC04 cũ từng byte). Kết quả: **285 kiểm tra PASS / 0 FAIL**; kịch bản khung hợp lệ gốc == sửa; VCU phát 0 khung CAN. `Tests/` nằm ngoài `sourceEntries` của `.cproject`.

| | text | data | bss | tổng |
|---|---|---|---|---|
| Trước | 125 036 | 480 | 12 128 | 137 644 |
| Sau | 132 404 | 480 | 16 152 | 149 036 |
| Chênh | +7 368 | 0 | +4 024 | +11 392 |

RAM mới: `can_slider_diag` 292 B + `can_slider_evt_log` 1800 B + `can_slider_trace` 1824 B + 64 B thanh ghi. Vùng găng: 1 lần/bản chụp, sao chép ~250 B (ước tính < 2 µs @168 MHz, **chưa đo bằng DWT**); ISR không dùng PRIMASK, không flash/printf/delay/malloc.

## 10. Rủi ro còn lại trên đường điều khiển (cần duyệt riêng trước khi đổi)

1. **`CAN_SLIDER_LEGACY_STRICT_VALIDATION = 1` (mặc định, `Can_Slider.h`)**: khung sai DLC/IDE/RTR không còn nuôi `last_rx_tick` và không chạy parser cũ. Với khung hợp lệ kết quả giống bản gốc (đã so dấu vết). Nếu Driver thật phát `0x180` với DLC khác 8 hoặc `0x280` DLC < 6, bản này sẽ **không nhận** → không vào được PHYSICAL. Phương án lui: đặt macro `= 0` (khôi phục đúng hành vi cũ, đã kiểm thử bằng dấu vết). Cần xác nhận DLC thật bằng USB–CAN trước khi nạp.
2. `last_rx_tick` vẫn **dùng chung** cho `Can_Slider_IsAlive()` (cả `0x180` và `0x280`): mất riêng một ID không làm `driver_can_lost` (timeout 2000 ms). Mất riêng `0x280` làm `thr_Val` cũ giữ nguyên trong `can_slider.slider_2` cho `slider_ok`/interlock. Đề xuất riêng: dùng `Can_Slider_CaptureSnapshot()` (đã sẵn) cho `slider_ok`/interlock.
3. `Can_Slider_IsAlive()` dùng `last_rx_tick == 0` làm "chưa nhận" (sai ở tick 0) và hiệu unsigned không chốt quá hạn → có thể "sống lại" sau 2^32 ms (~49,7 ngày) (đã chứng minh trong test 6b). Chưa sửa vì nằm trên đường bảo vệ.
4. Parser cũ gộp `(1,1)` thành `motor_direc = 0` (N) và mã lỗi lạ thành `error_code = 0` (không lỗi); `motor_temp`/`controller_temp` là `uint8_t` (nhiệt độ < 0 °C tràn). Trong dấu vết kịch bản 1, bản gốc nhận khung `0x180` DLC=4 toàn 0 vẫn chạy parser (`d[5]-40` tràn `uint8_t` thành 216) và vào lỗi nghiêm trọng giả; bản sửa loại khung đó.
5. `VCU_ApplyDriverFaultOverride()` so điện áp Driver với 74 V/72 V ngay khi Nấc 1 nếu `battery_voltage > 0` (đã ghi nhận trước đó, chưa đổi).
6. **Byte order**: macro `GET_U16_LE` trong `Can_Slider.c` thực chất là **big-endian** và đã chạy đúng trên Driver thật (75,7 V). Vector tham khảo trong prompt (little-endian, `B8 0B` = 3000 rpm) giải mã ra 47115 trên firmware hiện tại. Cần tài liệu CAN đúng model hoặc log thực để chốt; **không đổi**.

## 11. Dữ liệu còn thiếu thực sự cần để nghiệm thu

- Log USB–CAN có mốc thời gian kèm thao tác (nhả ga → ga tối đa, chọn số, brake) để chốt chu kỳ thật, DLC thật, thang ga, dấu/offset dòng DC.
- Tài liệu giao thức CAN đúng model SDJ-15KW-9655 (byte order, mã lỗi, ý nghĩa `control_mode`).
- Phía HMI: chưa hiển thị cờ chất lượng `3x160..183` (cần cập nhật bộ nhận, ngoài phạm vi firmware VCU).
- Đo thực: thời gian vùng găng, kênh phản hồi tiếp điểm contactor / điện áp PE4 / motor-enable (hiện chưa có phần cứng đo).
