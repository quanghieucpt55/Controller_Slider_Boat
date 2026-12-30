#ifndef _MODBUS_SLAVER_DEFINE_H_
#define _MODBUS_SLAVER_DEFINE_H_

// =======================  Input registers (3X) ================== //
// Chỉ đọc
#define ADR_INPUT_SIGNAL_QUALITY          0    // u16, chất lượng sóng (3x0)
#define ADR_INPUT_BMS_STATUS              1    // bit, trạng thái BMS (3x1)
/* Nhiệt độ từng vùng cell T1..T5 (CAN2 0x18F228F4) & số chu kỳ sạc-xả (0x18F128F4) — nằm gọn trong block 0..37 */
#define ADR_INPUT_PACK_TEMP_MASK          2    // u16: bit0..4 = cảm biến T1..T5 tồn tại
#define ADR_INPUT_PACK_TEMP_1             3    // s16: Nhiệt độ vùng cell T1 (°C), 0x7FFF = không có
#define ADR_INPUT_PACK_TEMP_2             4    // s16: Nhiệt độ vùng cell T2 (°C), 0x7FFF = không có
#define ADR_INPUT_PACK_TEMP_3             5    // s16: Nhiệt độ vùng cell T3 (°C), 0x7FFF = không có
#define ADR_INPUT_PACK_TEMP_4             6    // s16: Nhiệt độ vùng cell T4 (°C), 0x7FFF = không có
#define ADR_INPUT_PACK_TEMP_5             7    // s16: Nhiệt độ cảm biến T5/MOS (°C), 0x7FFF = không có
#define ADR_INPUT_PACK_CYCLE_COUNT        8    // u16: Số chu kỳ sạc-xả (Cyc)
#define ADR_INPUT_SOLAR_FAULT            10    // u16, 0=OK, 1=Mất kết nối RS485 MPPT, 2=Lỗi bảo vệ MPPT (3x10)
/* Khối MPPT Solar (FC04 11..28 — nằm gọn trong block 0..37 YPC đọc sẵn mỗi chu kỳ, tương thích ngược 100%) */
#define ADR_INPUT_MPPT_LINK_STATE        11    // u16: 0=Đang dò/Chưa thấy, 1=ONLINE, 2=Mất kết nối (Timeout >4.5s)
#define ADR_INPUT_MPPT_STATUS_FLAGS      12    // u16: Raw bitmap 40004 (b0..b5 lỗi/PV thấp, b6..b9 chế độ sạc, b15 Standby)
#define ADR_INPUT_MPPT_PV_VOLT           13    // u16: Điện áp tấm pin mặt trời PV (0.1 V)
#define ADR_INPUT_MPPT_CHG_VOLT          14    // u16: Điện áp ngõ sạc MPPT (0.1 V)
#define ADR_INPUT_MPPT_CHG_CURR          15    // u16: Dòng sạc thực tế MPPT (0.1 A)
#define ADR_INPUT_MPPT_POWER_W           16    // u16: Công suất sạc mặt trời tức thời (1 W, bão hòa 65535)
#define ADR_INPUT_MPPT_BATT_VOLT         17    // u16: Điện áp cực pin đo tại MPPT (0.1 V)
#define ADR_INPUT_MPPT_LOAD_CURR         18    // u16: Dòng ngõ ra tải DC của MPPT (0.1 A)
#define ADR_INPUT_MPPT_MODULE_TEMP       19    // s16: Nhiệt độ bên trong bộ sạc MPPT (°C)
#define ADR_INPUT_MPPT_ENERGY_WH_HI      20    // u32 HI: Tổng sản lượng điện mặt trời tích lũy (1 Wh)
#define ADR_INPUT_MPPT_ENERGY_WH_LO      21    // u32 LO: Tổng sản lượng điện mặt trời tích lũy (1 Wh)
#define ADR_INPUT_MPPT_BATT_TYPE         22    // u16: Loại pin cài trên MPPT (0=Lead, 1=GEL, 2=LiFePO4, 3=Li-ion, 4=User)
#define ADR_INPUT_MPPT_SET_EQ_VOLT       23    // u16: Áp sạc đầy / cân bằng cài đặt (0.1 V)
#define ADR_INPUT_MPPT_SET_FLOAT_VOLT    24    // u16: Áp sạc thả nổi cài đặt (0.1 V)
#define ADR_INPUT_MPPT_SET_DISCHG_VOLT   25    // u16: Ngưỡng cắt xả cài đặt (0.1 V)
#define ADR_INPUT_MPPT_SET_CURR_LIM      26    // u16: Giới hạn dòng sạc cài đặt (0.1 A)
#define ADR_INPUT_MPPT_SLAVE_DC_INFO     27    // u16: (slave_id << 8) | (dc_output_state & 0xFF)
#define ADR_INPUT_MPPT_AGE_MS            28    // u16: Tuổi gói hợp lệ gần nhất (ms), 0xFFFF = chưa từng nhận
#define ADR_INPUT_PACK_CAP_REMAIN_DAH    29    // u16: Dung lượng còn lại BMS CAN 0x18F128F4 (0.1 Ah)
#define ADR_INPUT_PACK_CAP_FULL_DAH      30    // u16: Dung lượng đầy thực tế BMS CAN 0x18F128F4 (0.1 Ah)
#define ADR_INPUT_PACK_SOH               31    // u16: Độ khỏe pin SOH BMS CAN 0x18F428F4 (%)

// Nhóm pin / cell
#define ADR_INPUT_PACK_VOLTAGE           32    // u16, điện áp pin (V*10) (3x32)
#define ADR_INPUT_PACK_CURRENT           33    // s16, dòng điện pin (A*10) (3x33)
#define ADR_INPUT_PACK_CAPACITY          34    // u16, dung lượng pin (3x34)
#define ADR_INPUT_CELL_TEMP              35    // u16, nhiệt độ cell (3x35)
#define ADR_INPUT_MOS_TEMP               36    // u16, nhiệt độ MOS (3x36)
#define ADR_INPUT_RUNTIME                37    // u16, thời gian chạy (3x37)

// Điện áp cell 1..30 (mỗi cell u16). Cell 1 bắt đầu tại 3x40.
#define ADR_INPUT_CELL_VOLT_BASE 40
#define ADR_INPUT_CELL31_VOLT 84
#define ADR_INPUT_CELL32_VOLT 85
#define ADR_INPUT_CELL_INVALID 0xFFFF
#define ADR_INPUT_CELL_VOLT(n) \
    (((n) >= 1 && (n) <= 30) ? (ADR_INPUT_CELL_VOLT_BASE + ((n) - 1)) : \
    ((n) == 31) ? ADR_INPUT_CELL31_VOLT : \
    ((n) == 32) ? ADR_INPUT_CELL32_VOLT : \
    ADR_INPUT_CELL_INVALID)

// Chỉ số cell max/min 
#define ADR_INPUT_CELL_MAX_INDEX         70    // 3x70
#define ADR_INPUT_CELL_MIN_INDEX         71    // 3x71
// Giá trị cell max/min
#define ADR_INPUT_CELL_MAX_VALUE         72    // 3x72
#define ADR_INPUT_CELL_MIN_VALUE         73    // 3x73
// Điện áp cell trung bình
#define ADR_INPUT_CELL_AVE_VALUE         74    // 3x74

// Cảnh báo BMS - Từng trường riêng lẻ (u16, mỗi giá trị 2 bit: 0=OK, 1=Warning, 2=Alarm, 3=Critical)
#define ADR_INPUT_BMS_ALM_CELL_OVERVOLT  75    // 3x75, Cell quá áp (bit 0-1)
#define ADR_INPUT_BMS_ALM_CELL_UNDERVOLT 76    // 3x76, Cell thấp áp (bit 2-3)
#define ADR_INPUT_BMS_ALM_DELTA_OVER     77    // 3x77, ΔV quá lớn (bit 8-9)
#define ADR_INPUT_BMS_ALM_DCHG_OC        78    // 3x78, Dòng xả quá (bit 10-11)
#define ADR_INPUT_BMS_ALM_CHG_OC         79    // 3x79, Dòng sạc quá (bit 12-13)
#define ADR_INPUT_BMS_ALM_TEMP_HIGH      80    // 3x80, Nhiệt độ cao (bit 14-15)
#define ADR_INPUT_BMS_ALM_TEMP_LOW       81    // 3x81, Nhiệt độ thấp (bit 16-17)
#define ADR_INPUT_BMS_ALM_SOC_LOW        82    // 3x82, SOC thấp (bit 20-21)
#define ADR_INPUT_BMS_ALM_COMM_FAULT     83    // 3x83, Lỗi truyền thông (bit 28-29)

#define ADR_INPUT_GPS_ACTIVE             86   // bit, 1 = GPS active/fix, 0 = chưa active (3x84)
#define ADR_INPUT_IMD_POS_RISO_KOHM      87   // u16, Riso POS (kOhm), 65535 = hở
#define ADR_INPUT_IMD_NEG_RISO_KOHM      88   // u16, Riso NEG (kOhm), 65535 = hở
#define ADR_INPUT_IMD_POLE_POS_DV        89   // V1 điện áp POS-GND_ANL (0.1V)
#define ADR_INPUT_IMD_POLE_NEG_DV        90   // V2 |NEG-GND_ANL| (0.1V)
#define ADR_INPUT_IMD_VPACK_DV           91   // Vpack dùng tính (0.1V), 0 = chưa có
#define ADR_INPUT_IMD_MV_POS             92   // ADS AIN0 khi EN_POS (mV)
#define ADR_INPUT_IMD_MV_NEG             93   // ADS AIN1 khi EN_NEG (mV)
#define ADR_INPUT_IMD_MV_BASE_POS        94   // ADS AIN0 khi EN OFF (mV)
#define ADR_INPUT_IMD_MV_BASE_NEG        95   // ADS AIN1 khi EN OFF (mV)
#define ADR_INPUT_IMD_POS_KOHM           125  // u16, Riso POS (kOhm)
#define ADR_INPUT_IMD_NEG_KOHM           126  // u16, Riso NEG (kOhm)
#define ADR_INPUT_IMD_EN_GPIO            127  // bit0=PC10 bit1=PC11
#define ADR_INPUT_IMD_MODE_ACTIVE        128  // mode đang active

// Nhóm Driver / động cơ
#define ADR_INPUT_DRIVER_VOLT            102   // u16, điện áp driver (3x102)
#define ADR_INPUT_DRIVER_CURRENT         103   // u16, dòng điện driver (3x103)
#define ADR_INPUT_BALANCE                104   // u16, cân số (3x104)
#define ADR_INPUT_SPEED                  105   // u16, tốc độ (3x105)
#define ADR_INPUT_MOTOR_TEMP             106   // u16, nhiệt độ motor (3x106)
#define ADR_INPUT_DRIVER_TEMP            107   // u16, nhiệt độ Driver (3x107)
#define ADR_INPUT_VELOCITY               108   // u16, vận tốc (3x108)
#define ADR_INPUT_DRIVER_FAULT           109   // u16, trạng thái motor: 0=OK, 1=warning, 2=fault (3x109)

#define ADR_INPUT_EVENT_POWER_STATUS     110   // u16, sự kiện thay đổi trạng thái công suất (3x110)
#define ADR_INPUT_EVENT_GEAR_STATUS		 111   // u16, sự kiện thay đổi trạng thái cần số (3x111)
#define ADR_INPUT_EVENT_SUDDEN_ACCELERATION 112   // u16, sự kiện tăng tốc đột ngột (3x112)
#define ADR_INPUT_EVENT_MOTOR_STATUS     113   // u16, sự kiện thay đổi trạng thái động cơ (3x113)
#define ADR_INPUT_EVENT_GPS_STATUS		 114   // u16, sự kiện thay đổi trạng thái GPS (3x114)
#define ADR_INPUT_EVENT_VCU_STATUS 		 115   // u16, sự kiện thay đổi trạng thái hệ thống (3x115)
#define ADR_INPUT_DRIVER_THR_STATUS      116   // u16, trạng thái validate/save ngưỡng lỗi driver (3x116)
#define ADR_INPUT_DRIVER_ALM_TEMP_HIGH   120   // u16, cảnh báo nhiệt controller cao (3x120)
#define ADR_INPUT_DRIVER_ALM_MOTOR_TEMP  121   // u16, cảnh báo nhiệt motor cao (3x121)
#define ADR_INPUT_DRIVER_ALM_UNDER_VOLT  122   // u16, cảnh báo thấp áp (3x122)
#define ADR_INPUT_DRIVER_ALM_OVER_VOLT   123   // u16, cảnh báo quá áp (3x123)
#define ADR_INPUT_IMD_MEASURE_WARN       124   // u16, cảnh báo lỗi phép đo IMD (0=OK, 1=Lỗi đo) (3x124)

// Nhóm GPS cho HMI (int32 gửi word cao trước)
#define ADR_INPUT_GPS_STATE              130   // u16, 0=lỗi, 1=có dữ liệu, 2=có giờ, 3=fix hợp lệ (3x130)
#define ADR_INPUT_GPS_LAT_HI             131   // int32 deg*1e7, word cao (3x131)
#define ADR_INPUT_GPS_LAT_LO             132   // int32 deg*1e7, word thấp (3x132)
#define ADR_INPUT_GPS_LON_HI             133   // int32 deg*1e7, word cao (3x133)
#define ADR_INPUT_GPS_LON_LO             134   // int32 deg*1e7, word thấp (3x134)
#define ADR_INPUT_GPS_SOG                135   // u16, tốc độ km/h*100 (3x135)
#define ADR_INPUT_GPS_COG                136   // u16, hướng độ*100 (3x136)

/* Trạng thái vận hành gọn nhẹ của các khối truyền thông & lưu trữ (FC04: 140..144) */
#define ADR_INPUT_SYS_MQTT_OK            140   // u16: 0=Offline, 1=Đã kết nối MQTT Server
#define ADR_INPUT_SYS_GPS_STATUS         141   // u16: 0=Mất dữ liệu, 1=Chưa Fix, 2=Đã Fix
#define ADR_INPUT_SYS_SD_STATUS          142   // u16: 0=Chưa cắm thẻ, 1=Đang ghi Log OK, 2=Lỗi thẻ/FS
#define ADR_INPUT_SYS_SD_CSV_COUNT       143   // u16: Số bản ghi CSV định kỳ đã lưu lên thẻ SD
#define ADR_INPUT_SYS_SD_OFFLINE_CNT     144   // u16: Số sự kiện offline đang chờ đẩy bù lên MQTT

/* =======================  ĐỢT 1: khối chỉ đọc FC04 160..183 =======================
 * Offset PDU tính từ 0 (Modbus Poll: địa chỉ 160 = 3x00161 nếu hiển thị 1-based).
 * Tất cả đọc từ MỘT bản chụp duy nhất (Can_Slider_CaptureSnapshot) nên không xé giữa các thanh ghi.
 * Quy ước MẤT DỮ LIỆU: 0xFFFF = chưa nhận / quá hạn / không xác định (KHÔNG phải 0).
 * Bộ đếm bão hòa tại 0xFFFF. Giá trị là dữ liệu driver BÁO, chưa phải bằng chứng cơ khí.
 * HMI cũ chưa đọc cờ chất lượng nên các thanh ghi cũ (3x104 chiều...) vẫn hiển thị như trước. */
#define ADR_INPUT_D1_SNAP_SEQ_HI         160   // u16, số thứ tự bản chụp (word cao)
#define ADR_INPUT_D1_SNAP_SEQ_LO         161   // u16, số thứ tự bản chụp (word thấp)
#define ADR_INPUT_D1_CH180_STATE         162   // u16, 0=chưa nhận 1=hợp lệ 2=quá hạn 3=xung đột 4=nội dung sai
#define ADR_INPUT_D1_CH180_AGE_MS        163   // u16 ms, tuổi khung 0x180+ID, 0xFFFF=chưa nhận/>65535
#define ADR_INPUT_D1_CH280_STATE         164   // u16, như trên cho 0x280+ID
#define ADR_INPUT_D1_CH280_AGE_MS        165   // u16 ms, tuổi khung 0x280+ID
#define ADR_INPUT_D1_QUALITY_FLAGS       166   // u16 bitmask SLIDER_QF_* (xem Can_Slider.h)
#define ADR_INPUT_D1_THR_RAW             167   // u16, ga THÔ 0..255 (KHÔNG phải %), 0xFFFF=mất/không xác định
#define ADR_INPUT_D1_THR_LAST_GOOD       168   // u16, ga thô của mẫu tốt gần nhất, 0xFFFF=chưa có
#define ADR_INPUT_D1_DIR_STATE           169   // u16, 0=N 1=Tiến 2=Lùi 3=Xung đột(1,1) 4=Ngoài miền 0xFFFF=Mất
#define ADR_INPUT_D1_RAW_FWD_REV         170   // u16, (forward<<8)|reverse thô; chỉ có nghĩa khi QF bit0=1
#define ADR_INPUT_D1_BRAKE_FB_STATE      171   // u16, Brake driver báo J2.24: 0=hết yêu cầu 1=yêu cầu khóa 2=ngoài miền 0xFFFF=mất
#define ADR_INPUT_D1_VCU_CMD_STATUS      172   // u16, LỆNH VCU: b0 YPC b1 contactor b2 disable_motor b3 KSI b4 N1 b5 N2 b6 interlock ga, b8-10 vcu_state, b12-13 ngữ cảnh nguồn
#define ADR_INPUT_D1_DRV_RAW_ERR         173   // u16, mã lỗi thô d[7] của driver, 0xFFFF=mất
#define ADR_INPUT_D1_DRV_ERR_CLASS       174   // u16, 0=không lỗi 1=lỗi đã biết 2=MÃ LẠ 0xFFFF=mất
#define ADR_INPUT_D1_PAIR_SKEW_MS        175   // u16 ms, lệch thời điểm giữa 0x180 và 0x280, 0xFFFF=không đủ hai nguồn
#define ADR_INPUT_D1_CH180_VALID_CNT     176   // u16, số khung 0x180 hợp lệ (bão hòa)
#define ADR_INPUT_D1_CH280_VALID_CNT     177   // u16, số khung 0x280 hợp lệ (bão hòa)
#define ADR_INPUT_D1_RX_REJECT_CNT       178   // u16, tổng khung bị loại (bus/IDE/RTR/ID/DLC/HAL)
#define ADR_INPUT_D1_CONTENT_ERR_CNT     179   // u16, số khung sai nội dung (ngoài miền, xung đột, mã lỗi lạ)
#define ADR_INPUT_D1_CH180_PERIOD_MS     180   // u16 ms, chu kỳ khung 0x180 gần nhất, 0xFFFF=chưa đủ 2 khung
#define ADR_INPUT_D1_CH280_PERIOD_MS     181   // u16 ms, chu kỳ khung 0x280 gần nhất
#define ADR_INPUT_D1_EVT_SEQ_LO          182   // u16, số thứ tự sự kiện chẩn đoán mới nhất (word thấp)
#define ADR_INPUT_D1_TRACE_COUNT         183   // u16, bit0-14 số mẫu trace, bit15 = đã đóng băng sau sự cố
#define ADR_INPUT_D1_FIRST               ADR_INPUT_D1_SNAP_SEQ_HI
#define ADR_INPUT_D1_LAST                ADR_INPUT_D1_TRACE_COUNT

/* =======================  ĐỢT 3: HỘP ĐEN SD & ĐỒNG BỘ 4G/MQTT (FC04 184..199) =======================
 * Offset PDU tính từ 0 (16 thanh ghi liên tiếp -> đọc trọn trong 1 khung FC04).
 * Toàn bộ lấy từ MỘT bản chụp nhất quán (EventSync_CaptureSnapshot). Bộ đếm bão hòa tại 0xFFFF. */
#define ADR_INPUT_D3_BOOT_ID_LO          184   // u16, mã phiên boot hiện tại (word thấp)
#define ADR_INPUT_D3_RESET_REASON        185   // u16 bitmask RCC->CSR (b0=PIN b1=POR b2=SFT b3=IWDG b4=WWDG b5=LPWR)
#define ADR_INPUT_D3_SYNC_STATE          186   // u16: 0=IDLE 1=WAIT_LINK 2=IN_FLIGHT 3=BACKOFF 4=COMMIT_PENDING
#define ADR_INPUT_D3_FLAGS               187   // u16 bitmask EVT_SYNC_FLAG_* (xem event_sync.h)
#define ADR_INPUT_D3_EVT_GENERATED       188   // u16, tổng sự kiện phát sinh (bão hòa)
#define ADR_INPUT_D3_EVT_PERSISTED       189   // u16, tổng sự kiện đã lưu bền vững xuống SD EVT_Q.BIN
#define ADR_INPUT_D3_EVT_ACKED           190   // u16, tổng sự kiện đã nhận đúng PUBACK(packet_id)
#define ADR_INPUT_D3_EVT_PENDING         191   // u16, tổng sự kiện đang chờ đồng bộ (SD + RAM staging)
#define ADR_INPUT_D3_EVT_DROPPED         192   // u16, tổng sự kiện bị từ chối khi đầy hàng đợi (không ghi đè im lặng)
#define ADR_INPUT_D3_RETRY_CNT           193   // u16, số lần thử gửi lại sự kiện (timeout/rớt mạng)
#define ADR_INPUT_D3_BAD_ACK_CNT         194   // u16, số PUBACK sai packet_id / trễ / trùng bị bỏ qua
#define ADR_INPUT_D3_SD_ERR_CNT          195   // u16, số lỗi đọc/ghi SD hoặc bản ghi CRC lỗi đã cô lập
#define ADR_INPUT_D3_CSV_EVT_CNT         196   // u16, số dòng lịch sử sự kiện đã ghi vào EVENTS.CSV
#define ADR_INPUT_D3_TEL_PENDING         197   // u16, số điểm quỹ đạo 30s đang chờ đẩy bù trong TEL_Q.BIN
#define ADR_INPUT_D3_TEL_ACKED           198   // u16, tổng điểm quỹ đạo 30s đã đẩy bù lên scharge/backup/<ID>
#define ADR_INPUT_D3_DROP_CYCLES         199   // u16, số lần mất kết nối 4G/MQTT trong phiên chạy
#define ADR_INPUT_D3_FIRST               ADR_INPUT_D3_BOOT_ID_LO
#define ADR_INPUT_D3_LAST                ADR_INPUT_D3_DROP_CYCLES

/* =======================  HÀNH TRÌNH GPS (FC04 200..227) =======================
 * Offset PDU tính từ 0 (28 thanh ghi liên tiếp -> đọc trọn trong 1 khung FC04).
 * Toàn bộ lấy từ MỘT bản chụp nhất quán (TripManager_CaptureSnapshot).
 * Các giá trị 32 bit (u32/s32) dùng thứ tự word CAO trước (_HI ở địa chỉ nhỏ, _LO ở địa chỉ lớn),
 * đồng bộ với ADR_INPUT_GPS_LAT_HI/LO (131..134) và ADR_INPUT_D1_SNAP_SEQ_HI/LO (160..161). */
#define ADR_INPUT_TRIP_SNAP_SEQ_HI       200   // u32 HI, số thứ tự bản chụp hành trình
#define ADR_INPUT_TRIP_SNAP_SEQ_LO       201   // u32 LO
#define ADR_INPUT_TRIP_ID_HI             202   // u32 HI, mã chuyến hiện tại (0 = chưa có chuyến)
#define ADR_INPUT_TRIP_ID_LO             203   // u32 LO
#define ADR_INPUT_TRIP_STATE             204   // u16: 0=IDLE, 1=CONFIRMING_START, 2=ACTIVE_MOVING, 3=ACTIVE_PAUSED
#define ADR_INPUT_TRIP_MOTION_STATE      205   // u16: 0=STATIONARY, 1=CONFIRMING_MOVE, 2=MOVING, 3=CONFIRMING_STOP, 4=GPS_LOST
#define ADR_INPUT_TRIP_GPS_QUALITY       206   // u16: 0=NO_DATA, 1=NO_FIX, 2=BAD_SAMPLE, 3=FIX_OK
#define ADR_INPUT_TRIP_FLAGS             207   // u16 bitmask TRIP_FLAG_* (xem trip_manager.h)
#define ADR_INPUT_TRIP_DIST_M_HI         208   // u32 HI, ĐÃ ĐI (m)
#define ADR_INPUT_TRIP_DIST_M_LO         209   // u32 LO
#define ADR_INPUT_TRIP_DIST_START_M_HI   210   // u32 HI, CÁCH ĐIỂM XUẤT PHÁT (m), 0xFFFFFFFF nếu cờ bit1=0
#define ADR_INPUT_TRIP_DIST_START_M_LO   211   // u32 LO
#define ADR_INPUT_TRIP_DURATION_S_HI     212   // u32 HI, THỜI GIAN CHUYẾN (s)
#define ADR_INPUT_TRIP_DURATION_S_LO     213   // u32 LO
#define ADR_INPUT_TRIP_MOVING_S_HI       214   // u32 HI, thời gian thực sự di chuyển (s)
#define ADR_INPUT_TRIP_MOVING_S_LO       215   // u32 LO
#define ADR_INPUT_TRIP_START_LAT_HI      216   // s32 HI, vĩ độ điểm xuất phát (độ * 1e7)
#define ADR_INPUT_TRIP_START_LAT_LO      217   // s32 LO
#define ADR_INPUT_TRIP_START_LON_HI      218   // s32 HI, kinh độ điểm xuất phát (độ * 1e7)
#define ADR_INPUT_TRIP_START_LON_LO      219   // s32 LO
#define ADR_INPUT_TRIP_SOG_FILT          220   // u16, SOG đã lọc (0.01 km/h), 0xFFFF = chưa sẵn/mất GPS
#define ADR_INPUT_TRIP_LAST_ID_HI        221   // u32 HI, mã chuyến trước gần nhất (0 = chưa có)
#define ADR_INPUT_TRIP_LAST_ID_LO        222   // u32 LO
#define ADR_INPUT_TRIP_LAST_DIST_M_HI    223   // u32 HI, quãng đường chuyến trước (m)
#define ADR_INPUT_TRIP_LAST_DIST_M_LO    224   // u32 LO
#define ADR_INPUT_TRIP_LAST_DUR_S_HI     225   // u32 HI, thời gian chuyến trước (s)
#define ADR_INPUT_TRIP_LAST_DUR_S_LO     226   // u32 LO
#define ADR_INPUT_TRIP_LAST_END_REASON   227   // u16: 0=NONE, 1=IGN_OFF, 2=POWER_LOSS_INTERRUPTED
#define ADR_INPUT_TRIP_FIRST             ADR_INPUT_TRIP_SNAP_SEQ_HI
#define ADR_INPUT_TRIP_LAST              ADR_INPUT_TRIP_LAST_END_REASON

// =======================  Holding registers (4X) ================== //
#define ADR_HOLD_DRIVER_TEMP_HIGH_C      150   // 4x150, ngưỡng nhiệt controller cao
#define ADR_HOLD_MOTOR_TEMP_HIGH_C       151   // 4x151, ngưỡng nhiệt motor cao
#define ADR_HOLD_DRIVER_UNDER_VOLT_V     152   // 4x152, ngưỡng thấp áp
#define ADR_HOLD_DRIVER_OVER_VOLT_V      153   // 4x153, ngưỡng quá áp
#define ADR_HOLD_DRIVER_ALM_TEMP_HIGH_C  154   // 4x154, ngưỡng cảnh báo nhiệt controller cao
#define ADR_HOLD_DRIVER_ALM_MOTOR_TEMP_C 155   // 4x155, ngưỡng cảnh báo nhiệt motor cao
#define ADR_HOLD_DRIVER_ALM_UNDER_VOLT_V 156   // 4x156, ngưỡng cảnh báo thấp áp
#define ADR_HOLD_DRIVER_ALM_OVER_VOLT_V  157   // 4x157, ngưỡng cảnh báo quá áp
#define ADR_HOLD_DRIVER_THR_SAVE         160   // 4x160, ghi 1 để lưu EPROM
#define ADR_HOLD_IMD_MODE_CMD            170   // 0=auto 1=POS 2=NEG 3=OFF
#define ADR_HOLD_IMD_EN_ACTIVE_HIGH      171   // 0=active-low 1=active-high
#define ADR_HOLD_IMD_VPACK_DV            172   // Vpack nhập tay (0.1V), 0 = lấy BMS
// =======================  Coils (0X) ================== //
// Có thể đọc/ghi 
#define ADR_COIL_LOGO_AC                 0     // Logo điều hòa  (0x0)
#define ADR_COIL_LOGO_LIGHT              1     // Logo Đèn       (0x1)
#define ADR_COIL_LOGO_SOLAR              2     // Logo NLMT      (0x2)
#define ADR_COIL_LOGO_BATTERY            3     // Logo PIN       (0x3)
#define ADR_COIL_LOGO_MOTOR              4     // Logo động cơ  (0x4)
#define ADR_COIL_LOGO_CHARGE             5     // Logo Sạc      (0x5)
#define ADR_COIL_MOS_CHARGE              6     // MOS sạc       (0x6)
#define ADR_COIL_MOS_DISCHARGE           7     // MOS xả        (0x7)
#define ADR_COIL_MOS_BALANCE             8     // MOS cân bằng  (0x8)
#define ADR_COIL_MOTOR_STATE         	 9     // Trạng thái đóng cơ (0x9)

// Lỗi BMS - Từng trường riêng lẻ (coil, mỗi giá trị 1 bit: 0=OK, 1=Lỗi)
#define ADR_COIL_BMS_ERR_LINE_RES_HIGH     10    // 0x10, Điện trở dây cao (bit 0)
#define ADR_COIL_BMS_ERR_MOS_OVERTEMP      11    // 0x11, MOS quá nhiệt (bit 1)
#define ADR_COIL_BMS_ERR_CELL_COUNT_MISMATCH 12  // 0x12, Số lượng cell không khớp (bit 2)
#define ADR_COIL_BMS_ERR_CUR_SENSOR_FAULT  13    // 0x13, Lỗi cảm biến dòng (bit 3)
#define ADR_COIL_BMS_ERR_CELL_OVERVOLT     14    // 0x14, Cell quá áp (bit 4)
#define ADR_COIL_BMS_ERR_PACK_OVERVOLT     15    // 0x15, Tổng áp pack cao (bit 5)
#define ADR_COIL_BMS_ERR_CHG_OVERCURRENT   16    // 0x16, Dòng sạc quá mức (bit 6)
#define ADR_COIL_BMS_ERR_CHG_SHORT         17    // 0x17, Ngắn mạch khi sạc (bit 7)
#define ADR_COIL_BMS_ERR_CHG_TEMP_HIGH     18    // 0x18, Nhiệt sạc cao (bit 8)
#define ADR_COIL_BMS_ERR_CHG_TEMP_LOW      19    // 0x19, Nhiệt sạc thấp (bit 9)
#define ADR_COIL_BMS_ERR_COMM_INNER_FAULT  20    // 0x20, Lỗi truyền thông nội bộ (bit 10)
#define ADR_COIL_BMS_ERR_CELL_UNDERVOLT    21    // 0x21, Cell thấp áp (bit 11)
#define ADR_COIL_BMS_ERR_PACK_UNDERVOLT    22    // 0x22, Pack thấp áp (bit 12)
#define ADR_COIL_BMS_ERR_DCHG_OVERCURRENT  23    // 0x23, Dòng xả quá mức (bit 13)
#define ADR_COIL_BMS_ERR_DCHG_SHORT        24    // 0x24, Ngắn mạch khi xả (bit 14)
#define ADR_COIL_BMS_ERR_DCHG_TEMP_HIGH    25    // 0x25, Nhiệt xả cao (bit 15)
#define ADR_COIL_BMS_ERR_CHG_MOS_FAULT     26    // 0x26, Lỗi MOS sạc (bit 16)
#define ADR_COIL_BMS_ERR_DCHG_MOS_FAULT    27    // 0x27, Lỗi MOS xả (bit 17)



// Lỗi Driver - Từng trường riêng lẻ (coil, mỗi giá trị 1 bit: 0=OK, 1=Lỗi)
#define ADR_COIL_DRIVER_OVER_CURRENT       28    // 0x28, Driver: Quá dòng
#define ADR_COIL_DRIVER_TEMP_HIGH          29    // 0x29, Driver: Nhiệt độ bộ ĐK cao
#define ADR_COIL_DRIVER_ENCODER_ERROR      30    // 0x30, Driver: Lỗi bộ mã hóa động cơ
#define ADR_COIL_DRIVER_CAN_COMM_ERROR     31    // 0x31, Driver: Lỗi truyền thông CAN
#define ADR_COIL_DRIVER_UNDER_VOLT         32    // 0x32, Driver: Điện áp quá thấp
#define ADR_COIL_DRIVER_OVER_VOLT          33    // 0x33, Driver: Điện áp quá cao
#define ADR_COIL_DRIVER_MOTOR_TEMP_HIGH    34    // 0x34, Driver: Nhiệt độ động cơ cao
#define ADR_COIL_DRIVER_MOTOR_TEMP_SENSOR  35    // 0x35, Driver: Lỗi cảm biến nhiệt độ động cơ
#define ADR_COIL_DRIVER_ACCEL_FAULT        36    // 0x36, Driver: Lỗi chân ga
#define ADR_COIL_DRIVER_ACCEL_SAFETY_INTERLOCK 37 // 0x37, Driver: Interlock nhả ga
#define ADR_COIL_DRIVER_ACCELERATE_CHARGE    38    // 0x38, Driver: Tăng tốc khi sạc
#define ADR_COIL_DRIVER_ACCELERATE_ERROR  39    // 0x39, Driver: Tăng tốc khi lỗi
#define ADR_COIL_DRIVER_ACCELERATE_INIT   40    // 0x40, Driver: Tăng tốc khi khởi tạo

// Lỗi IMD
#define ADR_COIL_IMD_FAULT_BOTH          60   // u16, lỗi IMD kép (0=OK,1=Fault)

// Lỗi hệ thống
#define ADR_COIL_SYSTEM_CAN_DRIVER       80
#define ADR_COIL_IMD_FAULT_ANY           81   // u16, lỗi IMD (0=OK,1=Fault)

#endif /* _MODBUS_SLAVER_DEFINE_H_ */
