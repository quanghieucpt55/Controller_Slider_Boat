# Hướng dẫn Hộp đen SD Card, Xuất file CSV & Đồng bộ 4G/MQTT — VCU ĐỢT 3

Tài liệu kỹ thuật triển khai **Đợt 3 (Nhật ký bền vững, Hộp đen MicroSD, Xuất CSV hậu kiểm & Đồng bộ bù 4G/MQTT)** cho bộ điều khiển trung tâm VCU STM32F407VET6 (Thuyền điện Trị An — `Controller_Slider`).

---

## 1. Kiến trúc tổng thể (Bền vững — Không mất bản ghi — Không chặn thời gian thực)

```
Sự kiện vận hành / cảnh báo (VCU, BMS, Driver, GPS, IMD, CAN)
   │
   ├──► (1) Hàng đợi đồng bộ bền vững EventSync (`EVT_Q.BIN` — A/B Header + CRC32)
   │         • Ghi bền vững xuống SD TRƯỚC khi truyền MQTT (khi SD đã mount)
   │         • Gán định danh bất biến: (device_id, boot_session_id, event_seq)
   │         • Peek (không xóa) ──► MQTT Publish QoS 1 (packet_id đơn điệu, DUP=0/1)
   │         • Chỉ Commit (tăng read_idx) khi nhận đúng PUBACK(packet_id)
   │         • Sai/trễ/trùng PUBACK, timeout, rớt 4G, mất nguồn: KHÔNG tăng read_idx
   │         • Đầy hàng đợi: KHÔNG ghi đè im lặng — bật cờ QUEUE_FULL & tăng bộ đếm drop
   │
   └──► (2) Lịch sử hộp đen CSV độc lập trên thẻ MicroSD (FAT16/FAT32)
             • `DYYMMDD.CSV` (hoặc `DATA_LOG.CSV` khi chưa có ngày thực): thông số 5 giây/lần
             • `EVENTS.CSV`: nhật ký tức thời mọi sự kiện, sự cố, boot/reset, mất/có 4G
             • `TRIPS.CSV` + `TRIP_CHK.BIN`: thống kê và checkpoint từng chuyến đi
             • Độc lập hoàn toàn với hàng đợi gửi MQTT (đồng bộ xong không xóa lịch sử CSV)
```

**Tính không chặn (Non-blocking):** Mỗi vòng lặp `SDLogger_Task()` chỉ thực hiện **tối đa 01 thao tác tệp** theo thứ tự ưu tiên:
1. `EventSync_ServiceStorage()` (commit header A/B sau `PUBACK` / lưu 1 sự kiện mới xuống `EVT_Q.BIN` / nạp sẵn 1 bản ghi đầu hàng đợi).
2. Ghi 1 dòng sự kiện tức thời ra `EVENTS.CSV`.
3. `TripManager_ServiceStorage()` (checkpoint `TRIP_CHK.BIN` / tổng kết `TRIPS.CSV`).
4. Ghi 1 dòng thông số vận hành 5 giây ra `DYYMMDD.CSV`.

---

## 2. Cơ chế chống mất dữ liệu khi mất nguồn & rớt sóng 4G

### 2.1. Cấu trúc nhị phân `EVT_Q.BIN`
- **2 khe Header A/B luân phiên (`0..95 B`, mỗi khe 48 B):**
  - Mỗi lần cập nhật `write_idx`/`read_idx` chỉ ghi sang khe còn lại với `hdr_seq` tăng đơn điệu và `CRC32` (IEEE 802.3).
  - Nếu mất nguồn giữa chừng khi đang ghi khe B, khe A vẫn nguyên vẹn 100% khi khởi động lại.
- **Mỗi bản ghi sự kiện `event_sync_record_t` (40 B, có `CRC32` riêng):**
  - Chứa `magic`, `boot_session_id`, `event_seq`, `uptime_s`, `event_data`, `prev_data`, `date_time[6]`, `event_code`, `time_quality`, `source`, `flags`, `crc32`.
  - **Phục hồi tail-write sau mất nguồn:** Nếu mất điện sau khi ghi bản ghi mới vào `write_idx` nhưng chưa kịp ghi header A/B, lần boot kế tiếp kiểm tra `tail_rec` trùng `boot_session_id` và `event_seq > last_written_seq` để tự động thu hồi bản ghi.
  - **Cô lập lỗi CRC cục bộ:** Nếu 1 bản ghi đơn lẻ bị hỏng CRC do thẻ lỗi, firmware chỉ cô lập đúng bản ghi đó (`corrupt_rec_skipped_cnt++`) và **giữ nguyên toàn bộ các bản ghi phía sau** (khắc phục lỗi cũ xóa sạch hàng đợi).
- **Chính sách khi đầy hàng đợi (KHÔNG ghi đè im lặng):**
  - Dung lượng `EVT_Q.BIN` = `32.768` bản ghi (vòng tròn theo `idx % 32768`, tối đa ~1,31 MB), bộ đệm RAM staging = `64` bản ghi.
  - Đạt `80%` (`>= 26.215` bản ghi): bật cờ `EVT_SYNC_FLAG_QUEUE_HIGH_WATER` (bit 3).
  - Đạt `100%`: từ chối ghi đè bản ghi cũ chưa ACK, bật `EVT_SYNC_FLAG_QUEUE_FULL` (bit 2), tăng `events_dropped_full` và ghi dòng cảnh báo `QUEUE_FULL` vào `EVENTS.CSV`.

### 2.2. Giao thức truyền MQTT QoS-1 (Peek / Matching PUBACK / Commit)
- Cấp phát `packet_id` đơn điệu `1..65535` (bỏ `0` theo chuẩn MQTT 3.1.1; bỏ cơ chế `rand()` cũ).
- Gửi lần đầu với `DUP = 0`; nếu quá hạn `6 s` hoặc rớt 4G giữa chừng, giữ nguyên `read_idx`, áp dụng exponential backoff (`1s → 2s → 4s → 8s`) và gửi lại **cùng sự kiện `(boot_session_id, event_seq)` với `DUP = 1`**.
- `Sim_MqttMsgHandle()` chỉ xác nhận commit khi `LWMQTT_PUBACK_PACKET` mang đúng `msg->id == simExpectedPubackId`. Mọi `PUBACK` sai ID, đến trễ hoặc lặp lại đều bị bỏ qua và đếm vào `bad_ack_cnt`.

---

## 3. Tính toán dung lượng thẻ nhớ MicroSD & độ bền ghi (Wear)

| Tệp trên thẻ MicroSD | Kích thước / bản ghi | Tần suất ghi | Dung lượng ước tính | Thời gian lưu trên thẻ 8 GB (~7.4 GB khả dụng) |
| :--- | :---: | :---: | :---: | :---: |
| `DYYMMDD.CSV` (telemetry 5s) | ~210 B/dòng | 12 dòng/phút | ~3.63 MB/ngày (24/7) / ~1.21 MB/ngày (8h/ngày) | **> 2.000 ngày liên tục 24/7 (> 5.5 năm)** |
| `EVENTS.CSV` (sự kiện hậu kiểm) | ~110 B/dòng | Theo biến cố (~200–500/ngày) | ~22–55 KB/ngày | Không đáng kể (< 20 MB/năm) |
| `TRIPS.CSV` (thống kê chuyến đi) | ~140 B/chuyến | 5–20 chuyến/ngày | ~1–3 KB/ngày | Không đáng kể (< 1 MB/năm) |
| `EVT_Q.BIN` (đệm sự kiện 4G) | `96 B + 32768 × 40 B` | Khi có sự kiện | **Cố định tối đa 1.31 MB** | Đệm tối đa **32.768 sự kiện** (> 3 tuần mất 4G liên tục), **không ghi đè im lặng** |
| `TEL_Q.BIN` (đệm telemetry 30s) | `96 B + 16384 × 372 B` | 30 s/gói 350B khi mất 4G | **Cố định tối đa 6.09 MB** | Đệm vòng (ring) **16.384 gói 350B ≈ 136,5 giờ (~5,7 ngày 24/24; > 17 ngày chạy 8h/ngày)**, tự đẩy bù qua `scharge/backup/<ID>` sau khi sạch `EVT_Q.BIN` |
| `TRIP_CHK.BIN` (checkpoint chuyến) | `2 × 112 B = 224 B` | 30 s/lần khi chạy | **Cố định 224 B** | Không tăng kích thước |

- **Khuyến nghị phần cứng:** Dùng thẻ MicroSD công nghiệp (Industrial / High-Endurance, FAT32, 8 GB – 32 GB) có bộ điều khiển wear-leveling nội bộ. Tổng lượng ghi ~4 MB/ngày (~1.5 GB/năm) ở mức rất thấp so với độ bền thẻ High-Endurance (> 10 TBW).

---

## 4. Cấu trúc các tệp CSV hậu kiểm (Mở trực tiếp bằng Excel)

### 4.1. `DYYMMDD.CSV` (36 cột — giữ nguyên 27 cột cũ + 9 cột hộp đen Đợt 3 ở cuối)
```text
DateTime,Uptime_s,VCU_State,BMS_V,BMS_A,SOC_pct,CellMax_mV,CellMin_mV,TempBMS_C,
Drv_V,Drv_A,RPM,Gear,TempDrv_C,TempMot_C,ErrBMS_Hex,ErrDrv_Hex,
RisoPos_kOhm,RisoNeg_kOhm,GPS_Stat,Sats,Lat,Lon,Speed_kmh,SIM_Stat,Signal_pct,MQTT_OK,
TimeQ,BootID,ThrRaw,DirState,BrakeFb,CanQF_Hex,TripID,TripDist_m,EvtPending
```

### 4.2. `EVENTS.CSV` (11 cột)
```text
DateTime,Uptime_s,BootID,EventSeq,TimeQ,Source,Event_Code,Event_Name,Prev_Hex,Value_Dec,Value_Hex
```
- `TimeQ`: `1` = thời gian thực (RTC/GPS UTC+7), `0` = uptime fallback.
- `Source`: `VCU`, `BMS`, `DRIVER`, `GPS`, `IMD`, `SYS`, `CAN_D1`, `NET`.
- Mã sự kiện hộp đen mới: `30 = SYS_BOOT` (`Value = reset_reason`), `31 = NET_LINK` (`1=Online, 0=Offline`), `32 = QUEUE_FULL`.

### 4.3. `TRIPS.CSV` (16 cột — quản lý bởi `TripManager`)
```text
TripID,EndReason,StartTime,StartTimeQ,EndTime,EndTimeQ,StartLat,StartLon,LastLat,LastLon,LastPosUptime_s,Dist_m,Duration_s,Moving_s,GpsLost_s,Flags_Hex
```

---

## 5. Hợp đồng truyền về máy chủ & Trạng thái TLS

### 5.1. Tương thích 100% Backend `battery.dgt-iot.com.vn:19030` (không cần sửa Backend)
- **Ưu tiên 1 — Live (`scharge/log/<ID>`):** Khung nhị phân 350 byte (`Boat_Frame_Ping_Complete`, checksum `FrameCheck`).
- **Ưu tiên 2 — Sự kiện & Cảnh báo (`scharge/event/<ID>`):** Khung 8 byte (`date_time[6], detail_byte, event_code`) phát qua MQTT QoS 1 có `packet_id` đơn điệu, cờ `DUP`, chỉ commit khi nhận đúng `PUBACK`:
  - Byte `buf[6]` (cột `Group` trên `DeviceSchargeEventLog_DataHandle.cs` & MySQL `scharge_event_log`) được tận dụng để truyền chi tiết trạng thái mà không cần sửa Backend: `0` = OFF / Số `N` / **Hết lỗi (Cleared)**; với `Error_BMS`/`Error_Driver` là vị trí bit lỗi `1..32` (`| 0x80` nếu có đồng thời nhiều lỗi); với `ChDirection_Motor` là `1=D, 2=R, 3=Xung đột`; với `Sudden_Acceleration` là `RPM / 100`.
- **Ưu tiên 3 — Đẩy bù quỹ đạo & thông số 30s/điểm (`scharge/backup/<ID>`):**
  - Khi mất kết nối 4G và đã có giờ thực (RTC/GPS), mỗi 30 giây VCU chụp trọn 1 khung telemetry `350 B` lưu vào `TEL_Q.BIN` (`16.384` gói ≈ `136,5` giờ mất 4G liên tục).
  - Khi có sóng 4G trở lại, **chỉ sau khi `EVT_Q.BIN` đã đẩy hết về `0`**, VCU mới rải từng điểm từ `TEL_Q.BIN` lên `scharge/backup/<ID>` (cách nhau `≥ 1 s`). Backend tự gọi `DecodeDateTimeBackup()` giữ nguyên mốc thời gian cũ, không ghi đè Redis Live, và lưu vào `scharge_log` bằng `INSERT IGNORE`. (Trên Frontend `/main/eboat` chỉ cần bỏ qua bản tin SignalR có `IsBackup === true` ở màn hình Live).

### 5.2. Hợp đồng JSON có phiên bản (v2) sẵn sàng cho đội Web/Server
Firmware đã tích hợp và kiểm thử hai hàm đóng gói JSON chuẩn trong `Library_User/Boat/Frame/boat_frame.c`:
- **Telemetry v2** (`Boat_Frame_TelemetryV2_Json`, gợi ý topic `etour/v2/telemetry/<ID>`):
```json
{"v":2,"type":"telemetry","dev":1000000,"fw":"V1.0.0","boot":1,"ts":"2026-12-30T09:30:15+07:00","tq":1,"up_s":120,"gps":{"st":3,"sats":9,"lat":110923456,"lon":1070345678,"sog_x100":1250,"cog_x100":0},"bms":{"conn":1,"v_x10":754,"a_x10":-125,"soc":84,"cmax":3340,"cmin":3328,"t":32,"err":0},"drv":{"qf":3,"v_x10":752,"a_x10":0,"rpm":0,"thr":0,"dir":0,"brk":0,"tc":28,"tm":24,"err":0},"io":{"vcu":1,"ksi":1,"ct":1,"men":1},"mppt":{"st":"pending_dot2","v_x10":0,"a_x10":0,"kwh_x100":0},"imd":{"pos_k":520,"neg_k":610,"flt":0},"comm":{"csq":82,"mqtt":1,"tls":0,"sd":1,"pend":0,"drop":0,"qfull":0},"trip":{"id":1,"st":2,"dist_m":1250,"dur_s":410,"wh_km_valid":0,"wh_km":0,"solar_kwh":0}}
```
- **Event v2** (`Boat_Frame_EventV2_Json`, gợi ý topic `etour/v2/event/<ID>`):
```json
{"v":2,"type":"event","dev":1000000,"fw":"V1.0.0","evt_id":"1000000-3-19","boot":3,"seq":19,"ts":"2026-12-30T14:12:45+07:00","tq":1,"up_s":915,"src":2,"code":3,"name":"ERROR_DRIVER","prev":0,"val":4,"dup":1}
```
  - **Khử trùng lặp phía Server (Idempotency):** Dùng khóa duy nhất `evt_id = "<dev>-<boot>-<seq>"` (UPSERT/INSERT IGNORE) để đạt **0 mất bản ghi, 0 trùng lặp** kể cả khi mất điện ngay sau `PUBACK` trước khi kịp commit header SD.

### 5.3. Trạng thái TLS (Báo cáo trung thực)
- **Hiện trạng:** Kết nối hiện hành sử dụng **TCP thuần (`PLAIN_TCP`)** tới `battery.dgt-iot.com.vn:19030` qua lệnh `AT+QIOPEN=1,0,"TCP",...` (cờ `EVT_SYNC_FLAG_TLS_ACTIVE = 0`, JSON báo `"tls":0`).
- **Lý do chưa bật TLS trong mã nguồn:** Cổng `19031` (`SERVER_PORT_SERCURITY`) chưa được xác minh chứng chỉ CA/SNI/broker TLS từ đội quản trị máy chủ, và `sim.c` hiện chưa có chuỗi AT SSL của Quectel EC800M-CN (`AT+QFUPL` nạp CA, `AT+QSSLCFG="seclevel",1,1`, `AT+QSSLCFG="cacert",1,"UFS:ca.pem"`, `AT+QSSLOPEN`).
- **Nguyên tắc:** Không giả lập TLS và không tự động hạ cấp âm thầm về plaintext khi chế độ TLS được yêu cầu. Khi đội Server cung cấp cổng MQTTS + Root CA, triển khai nhánh `AT+QSSLOPEN` với xác thực chứng chỉ (`seclevel=1` hoặc `2`) và bật cờ `EVT_SYNC_FLAG_TLS_ACTIVE = 1` chỉ sau khi handshake TLS thật thành công.

---

## 6. Bảng thanh ghi Modbus FC04 (`184..199`) & Live Expressions

Đọc trọn 16 thanh ghi liên tiếp `FC04` bắt đầu tại offset **184** (Modbus Poll 1-based: `3x00185..3x00200`):

| Offset FC04 | Tên hằng số | Ý nghĩa |
| :---: | :--- | :--- |
| **184** | `ADR_INPUT_D3_BOOT_ID_LO` | Mã phiên khởi động `boot_session_id` (u16 thấp) |
| **185** | `ADR_INPUT_D3_RESET_REASON` | Cờ nguyên nhân reset STM32 (`b0=PIN, b1=POR, b2=SFT, b3=IWDG, b4=WWDG, b5=LPWR`) |
| **186** | `ADR_INPUT_D3_SYNC_STATE` | `0=IDLE, 1=WAIT_LINK, 2=IN_FLIGHT, 3=BACKOFF, 4=COMMIT_PENDING` |
| **187** | `ADR_INPUT_D3_FLAGS` | `b0=SD_OK, b1=Q_LOAD, b2=Q_FULL, b3=HI_WATER, b4=SD_ERR, b5=IN_FLIGHT, b6=MQTT_UP, b7=TLS, b8=CORRUPT_REC, b9=RAM_FB, b10=TEL_PENDING` |
| **188** | `ADR_INPUT_D3_EVT_GENERATED` | Tổng sự kiện phát sinh |
| **189** | `ADR_INPUT_D3_EVT_PERSISTED` | Tổng sự kiện đã lưu bền vững vào `EVT_Q.BIN` |
| **190** | `ADR_INPUT_D3_EVT_ACKED` | Tổng sự kiện đã được Server xác nhận khớp `PUBACK(packet_id)` |
| **191** | `ADR_INPUT_D3_EVT_PENDING` | Số sự kiện đang chờ đồng bộ (`SD + RAM`) — đồng bộ với thanh ghi cũ `144` |
| **192** | `ADR_INPUT_D3_EVT_DROPPED` | Tổng sự kiện bị từ chối khi đầy hàng đợi (không ghi đè im lặng) |
| **193** | `ADR_INPUT_D3_RETRY_CNT` | Số lần gửi lại do timeout/rớt 4G |
| **194** | `ADR_INPUT_D3_BAD_ACK_CNT` | Số gói `PUBACK` sai `packet_id` / trễ / trùng đã bị bỏ qua |
| **195** | `ADR_INPUT_D3_SD_ERR_CNT` | Số lỗi đọc/ghi SD hoặc bản ghi CRC lỗi đã cô lập |
| **196** | `ADR_INPUT_D3_CSV_EVT_CNT` | Tổng dòng đã ghi vào `EVENTS.CSV` |
| **197** | `ADR_INPUT_D3_TEL_PENDING` | Số điểm quỹ đạo 30s đang chờ đẩy bù trong `TEL_Q.BIN` |
| **198** | `ADR_INPUT_D3_TEL_ACKED` | Tổng điểm quỹ đạo 30s đã đẩy bù thành công lên `scharge/backup/<ID>` |
| **199** | `ADR_INPUT_D3_DROP_CYCLES` | Số chu kỳ mất kết nối 4G/MQTT trong phiên chạy |

**Biến Live Expressions (STM32CubeIDE):**
- `g_evt_sync_live` (kiểu `event_sync_live_debug_t`): xem trực tiếp toàn bộ 26 trường 32-bit không bão hòa (`boot_session_id`, `sd_read_idx`, `sd_write_idx`, `events_generated`, `events_persisted`, `events_acked`, `events_pending_sd`, `events_dropped_full`, `retry_cnt`, `wrong_ack_cnt`, `dup_or_late_ack_cnt`, `corrupt_rec_skipped_cnt`, `tail_rec_recovered_cnt`, `link_drop_cnt`, `link_recover_cnt`).

---

## 7. Kế hoạch đo kiểm trên bo mạch (03 chu kỳ mất/có sóng 4G & rút nguồn)

1. **Chuẩn bị:** Cắm thẻ MicroSD FAT32 sạch vào VCU, mở Modbus Poll đọc `FC04 140..144` và `184..199`, theo dõi log Broker MQTT (`scharge/event/1000000`).
2. **Kiểm tra khởi động:** Quan sát `184 (BOOT_ID)` tăng +1 sau mỗi lần rút/cấp lại nguồn 12V, `185 (RESET_REASON)` báo đúng `POR` (`0x0002`) hoặc `PIN` (`0x0001`), `187 bit0=1` (`SD_OK`), `187 bit6=1` (`MQTT_UP`).
3. **Thử 03 chu kỳ mất/có sóng 4G (tiêu chí mục `e`):**
   - **Chu kỳ 1..3:** Tháo anten/rút SIM (hoặc tắt mạng broker), đợi `140 (MQTT_OK) = 0` và `199 (DROP_CYCLES)` tăng +1.
   - Trong lúc mất sóng, tạo chuỗi sự kiện biết trước (gạt số N→D→N→R→N, ngắt/nối CAN Driver 3 giây để phát sinh rồi hết lỗi, tắt/mở khóa Nấc 2). Ghi lại số sự kiện tăng trên `188 (GENERATED)` và `191 (PENDING)`.
   - Cắm lại anten/SIM, đợi `140 = 1`. Kiểm tra `191 (PENDING)` giảm về `0`, `190 (ACKED) == 188 (GENERATED)`, đối chiếu 100% sự kiện xuất hiện trên server không thiếu, không đảo thứ tự.
4. **Thử mất nguồn đột ngột khi đang lưu đệm:** Tạo 5 sự kiện lúc mất 4G (`191 = 5`), rút nguồn 12V VCU, cấp nguồn lại có 4G → kiểm tra `184 (BOOT_ID)` tăng +1 và toàn bộ 5 sự kiện cũ vẫn tự đẩy bù về `0`.
5. **Hậu kiểm thẻ MicroSD trên PC:** Rút thẻ đọc bằng đầu đọc thẻ, mở `DYYMMDD.CSV`, `EVENTS.CSV`, `TRIPS.CSV` bằng Excel xác nhận đủ tiêu đề, cột khớp, dữ liệu ngày/giờ và sự cố đầy đủ.
