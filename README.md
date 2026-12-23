# Firmware Controller_Slider (Mạch Mới 2 Tầng — STM32F407VET6)

Tài liệu kỹ thuật của firmware chính thức điều khiển & giám sát thuyền điện trên bo mạch 2 tầng **STM32F407VET6**, bao gồm sơ đồ chân MCU theo schematic, kiến trúc các khối chức năng (**VCU, CAN BMS/Driver, IMD ADS1115, SIM 4G EC800M-CN, GPS Quectel L70, MicroSD FatFs Logger, RS485 Modbus RTU**) và bảng thanh ghi trạng thái hệ thống.

---

## 1. Sơ đồ chân MCU (STM32F407VET6 — LQFP100) theo Schematic

| Khối chức năng | Chân MCU | Tín hiệu Schematic | Chế độ / Ngoại vi | Ghi chú phần cứng |
|---|---|---|---|---|
| **SIM 4G (Quectel EC800M-CN)** | `PC6` / `PC7` | `MCU_TXD_SIM_T1` / `MCU_RXD_SIM_T1` | `USART6` (115200 8N1) | Giao tiếp AT & Transparent TCP/MQTT |
| | `PD15` | `RESET_N_CPU` (EN `AP64352`) | `GPIO_OUTPUT_PP` | **Luôn giữ `HIGH`** cấp nguồn `3V9_BAT_SIM` |
| **GPS (Quectel L70 — Tầng 2)** | `PB10` / `PB11` | `GPS_MCU_TX_T1` / `GPS_MCU_RX_T1` | `USART3` (9600 8N1) + `DMA1_Stream1` | Circular DMA; `PB11` bật `GPIO_PULLUP` |
| | `PE15` | `GPS_RST_T1` $\rightarrow$ `GPS_RST_T2` | `GPIO_OUTPUT_PP` | Qua NPN `C1815` đảo logic: `LOW` = Hoạt động |
| **Thẻ nhớ MicroSD (`THE NHO` Tầng 2)** | `PB12` | `SD_DO` (`DAT0` / `MISO`) | `GPIO_INPUT` (`PULLUP`) | Software SPI Mode 0 |
| | `PB13` | `SD_DI` (`CMD` / `MOSI`) | `GPIO_OUTPUT_PP` | Idle `HIGH` |
| | `PB14` | `SD_SCLK` (`CLK` / `SCK`) | `GPIO_OUTPUT_PP` | Idle `LOW` (~118 kHz khi Init, ~2.2 MHz khi Đọc/Ghi) |
| | `PB15` | `SD_CD` (Card Detect) | `GPIO_INPUT` (`PULLUP`) | Nhận diện cắm/rút thẻ nóng (chống dội 100 ms) |
| | `PD8` | `SD_CS` (`DAT3` / `CS`) | `GPIO_OUTPUT_PP` | Active-`LOW`, Idle `HIGH` |
| | `PD9` | `SD_RST` (Gate `Q3 AO3401`) | `GPIO_OUTPUT_PP` | `LOW` = Mở `Q3` cấp nguồn LDO `IC1` (`3V3_SD`) |
| **Flash ngoài (W25Q16)** | `PE8..PE11` | `CS / CLK / MISO / MOSI_FLASH` | Software SPI | Pin 39=`PE8`(CS), 40=`PE9`(CLK), 41=`PE10`(MISO), 42=`PE11`(MOSI) |
| **RTC (DS1302)** | `PE12..PE14` | `SCK_RTC / SDA_RTC / RST_RTC` | Software 3-Wire | Pin 43=`PE12`(SCK), 44=`PE13`(SDA), 45=`PE14`(RST) |
| **EEPROM (24C04)** | `PC9` / `PA8` | `SCL_DS1307` / `SDA_DS1307` | Software I2C | Lưu ngưỡng lỗi Driver & cấu hình chu kỳ gửi mạng |
| **RS485 Modbus RTU Slave** | `PD5` / `PD6` | `CPU_TX_RS485_1` / `CPU_RX_RS485_1` | `USART2` (9600 8N1) | Giao tiếp HMI / Giám sát (Slave ID = `1`) |
| **CAN1 (Driver Động cơ)** | `PD0` / `PD1` | `CAN1_RX` / `CAN1_TX` | `CAN1` | Điều khiển & giám sát bộ điều khiển động cơ |
| **CAN2 (BMS Jikong)** | `PB5` / `PB6` | `CAN2_RX` / `CAN2_TX` | `CAN2` | Đọc điện áp, dòng, SOC, nhiệt độ, 30 cell, mã lỗi BMS |
| **IMD Cách điện (ADS1115)** | `PB8` / `PB9` | `SCL_ADC` / `SDA_ADC` | `I2C1` (100 kHz) | Đo điện trở cách điện $R_{\text{iso}+}, R_{\text{iso}-}$ non-blocking |
| | `PC10` / `PC11` | `EN_POS_CPU` / `EN_NEG_CPU` | `GPIO_OUTPUT_PP` | Active-`LOW` (nhả = `HIGH`) |
| **6 Ngõ ra Relay (`Ctr_Out`)** | `PC13`, `PE6..PE2` | `Ctr_Out_1` .. `Ctr_Out_6` | `GPIO_OUTPUT_PP` | `Early_RelaySafeInit()` chống giật relay lúc khởi động. `Ctr_Out_6` (`PE2`) = coil Contactor chính, `Ctr_Out_5` (`PE3`) = nguồn màn hình YPC, `Ctr_Out_4` (`PE4`) = Disable Motor |
| **8 Ngõ vào Số (`Digital_Input`)** | `PC5, PC4`, `PA7..PA4, PA2, PA1` | `Digital_Input_1` .. `Digital_Input_8` | `GPIO_INPUT` | Ngõ vào tín hiệu số. `Digital_Input_5` (`PA5`) = Khóa điện nấc 1, `Digital_Input_6` (`PA4`) = Khóa điện nấc 2 (Opto active-`LOW`) |
| **LED Trạng thái & Báo lỗi** | `PB0` / `PB1` | `LED_RED` / `LED_GREEN` | `GPIO_OUTPUT_PP` | `PB1` nháy Heartbeat 2 Hz; nháy mã lỗi qua `Led_Error` |
| **Nút nhấn** | `PD11..PD13` | `Button_3 / Button_2 / Button_1` | `GPIO_INPUT` | Ngõ vào nút nhấn |

> **Lưu ý phần cứng trên PCB tầng 2 (`THE NHO`):** Kiểm tra mã linh kiện / chiều chân MOSFET `Q3 (AO3401)` để đảm bảo khi `PD9 = LOW`, chân `VIN` của LDO `IC1` nhận đủ `~5.0V` và đầu ra tụ `C34` (`3V3_SD`) đạt đủ **`3.3V`**.

---

## 2. Cấu trúc thư mục & Kiến trúc các khối chức năng

- `Core/`: Khởi tạo xung nhịp 168 MHz, GPIO an toàn relay, CAN1/CAN2, USART2/3/6, I2C1, TIM2, IWDG (~3.74s), RTC DS1302 và vòng lặp điều phối non-blocking.
- `Library_User/VCU_State/` & `DriverFaultConfig/`: Máy trạng thái điều khiển thuyền (`INIT`, `CAN`, `PHYSICAL`, `CHARGE`, `ERROR`), bảo vệ interlock chân ga, điều khiển Contactor/Motor và quản lý ngưỡng cảnh báo/lỗi lưu EEPROM.
- `Library_User/BMS_Jihong/` & `Controller_Slider/`: Giải mã **CAN2** BMS Jikong (`PB5/PB6`, FIFO1) và giao tiếp **CAN1** Driver động cơ (`PD0/PD1`, FIFO0). Lớp quan sát/chẩn đoán Driver (Đợt 1) xem [Docs/DOT1_CAN_SLIDER_MODBUS_TEST_GUIDE.md](Docs/DOT1_CAN_SLIDER_MODBUS_TEST_GUIDE.md).
- `Library_User/ADS1115/` & `IMD/`: Đo giám sát cách điện DC non-blocking qua ADC ADS1115.
- `Library_User/Network/`:
  - Kết nối 4G TCP Transparent Mode & MQTT tới `battery.dgt-iot.com.vn:19030` (`ID_DEVICE = 1000000`).
  - Xác thực PDP IP qua `AT+QIACT?`, chờ `AT+QIOPEN` non-blocking tối đa 150s, khớp dòng AT chính xác (`CONNECT` vs `CONNECT FAIL`), thoát Transparent Mode an toàn bằng `+++` với guard-time 1.5s.
- `Library_User/GNSS/`:
  - Thu NMEA liên tục từ Quectel L70 bằng `USART3` Circular DMA, tự phục hồi lỗi `ORE/FE/NE/PE`.
  - Giải mã `GPRMC, GNRMC, GPGGA, GNGGA` kèm kiểm tra checksum, cảnh báo timeout 5s (xóa tọa độ/vận tốc cũ khi mất định vị) và tự động đồng bộ giờ Việt Nam (`UTC + 7`) cho hệ thống/RTC.
- `Library_User/Storage/` (`sdcard_spi.c`, `FatFs/`, `extern_flash.c`, `extern_rom.c`):
  - Driver MicroSD Software SPI Mode 0 kèm CRC7 tự động, hỗ trợ cắm nóng (hot-plug) và giữ nhịp Modbus/Watchdog ngay trong lúc chờ thẻ ghi Flash.
  - Hệ thống tệp **FatFs R0.12c (`FAT16 / FAT32`)**.
- `Library_User/Boat/` (`Frame/boat_frame.c`, `Log/boat_log.c`, `Log/sd_logger.c`):
  - Đóng gói khung bản tin MQTT Ping 350 byte và bản tin Sự kiện 8 byte.
  - **Ghi Log thẻ nhớ MicroSD 3 kênh đồng thời:**
    1. **`DYYMMDD.CSV`** (hoặc `DATA_LOG.CSV` khi chưa có ngày lịch thực): Ghi định kỳ mỗi **5 giây** 27 cột thông số vận hành (BMS, Driver, IMD, GPS, SIM/MQTT, VCU), mở trực tiếp trên máy tính bằng Excel/Notepad.
    2. **`EVENTS.CSV`**: Ghi tức thời mọi sự kiện vận hành & mã lỗi phát sinh.
    3. **`EVT_Q.BIN`**: Hàng đợi nhị phân lưu bù sự kiện khi mất sóng 4G (tối đa 4.096 sự kiện, bảo toàn qua mất điện) và tự động đẩy bù lên MQTT Server ngay khi có kết nối trở lại.

---

## 3. Thanh ghi Modbus RTU Giám sát Hệ thống (`Slave ID = 1`, `9600 8N1`)

Bên cạnh bảng thanh ghi HMI tiêu chuẩn (Input Registers `0..136`, Holding Registers `150..172`, Coils `0..81` định nghĩa tại `Library_User/ModbusRTU/modbus_slave_define.h`), hệ thống cung cấp 5 thanh ghi trạng thái vận hành gọn nhẹ tại **FC04 (`Address = 140`, `Quantity = 5`)**:

| Địa chỉ FC04 | Tên thanh ghi | Ý nghĩa |
|---|---|---|
| `140` | `ADR_INPUT_SYS_MQTT_OK` | `0`: Offline \| **`1`: Đã kết nối MQTT Server** |
| `141` | `ADR_INPUT_SYS_GPS_STATUS` | `0`: Mất dữ liệu (>5s) \| `1`: Có NMEA, chưa Fix \| **`2`: Đã định vị (Fixed)** |
| `142` | `ADR_INPUT_SYS_SD_STATUS` | `0`: Chưa cắm thẻ \| **`1`: Đã mount FAT & đang ghi Log OK** \| `2`: Lỗi thẻ / File System |
| `143` | `ADR_INPUT_SYS_SD_CSV_COUNT` | Số dòng thông số định kỳ 5s đã ghi thành công vào file `.CSV` |
| `144` | `ADR_INPUT_SYS_SD_OFFLINE_CNT` | Số sự kiện offline đang chờ trong `EVT_Q.BIN` để gửi bù lên MQTT |

### 3.1. Khối chỉ đọc Đợt 1 — FC04 `160..183` (24 thanh ghi, đọc từ MỘT bản chụp duy nhất)

Giá trị `0xFFFF` = chưa nhận / quá hạn / không xác định (KHÔNG phải 0). Địa chỉ cũ `0..144` không thay đổi. Chi tiết, ý nghĩa bit và cách kiểm tra: [Docs/DOT1_CAN_SLIDER_MODBUS_TEST_GUIDE.md](Docs/DOT1_CAN_SLIDER_MODBUS_TEST_GUIDE.md). Test ngoại tuyến: `Tests\dot1_can_slider\run_tests.bat`.
