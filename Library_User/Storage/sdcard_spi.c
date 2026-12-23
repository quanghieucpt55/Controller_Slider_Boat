#include "sdcard_spi.h"
#include "dwt_delay.h"
#include "modbus_slave_comp.h"
#include "wdt.h"
#include <string.h>

/*
 * Driver MicroSD Software SPI Mode 0 (CPOL=0, CPHA=0) — Mạch tầng 2:
 *   - PB12: SD_DO   (MISO / DAT0) — Input Pull-Up
 *   - PB13: SD_DI   (MOSI / CMD)  — Output Push-Pull
 *   - PB14: SD_SCLK (SCK  / CLK)  — Output Push-Pull
 *   - PB15: SD_CD   (Card Detect) — Input Pull-Up
 *   - PD8 : SD_CS   (CS   / DAT3) — Output Push-Pull (active-LOW)
 *   - PD9 : SD_RST  (Gate Q3 AO3401 cấp nguồn IC1 -> 3V3_SD: LOW = ON)
 */

#define SD_CS_HIGH()     (SD_CS_GPIO_Port->BSRR = SD_CS_Pin)
#define SD_CS_LOW()      (SD_CS_GPIO_Port->BSRR = ((uint32_t)SD_CS_Pin << 16u))

#define SD_SCK_HIGH()    (SD_SCLK_GPIO_Port->BSRR = SD_SCLK_Pin)
#define SD_SCK_LOW()     (SD_SCLK_GPIO_Port->BSRR = ((uint32_t)SD_SCLK_Pin << 16u))

#define SD_MOSI_HIGH()   (SD_DI_GPIO_Port->BSRR = SD_DI_Pin)
#define SD_MOSI_LOW()    (SD_DI_GPIO_Port->BSRR = ((uint32_t)SD_DI_Pin << 16u))

#define SD_MISO_READ()   (((SD_DO_GPIO_Port->IDR & SD_DO_Pin) != 0u) ? 1u : 0u)
#define SD_CD_READ()     (((SD_CD_GPIO_Port->IDR & SD_CD_Pin) != 0u) ? 1u : 0u)

#define SD_SPI_CMD0      0u
#define SD_SPI_CMD1      1u
#define SD_SPI_CMD8      8u
#define SD_SPI_CMD9      9u
#define SD_SPI_CMD12     12u
#define SD_SPI_CMD16     16u
#define SD_SPI_CMD17     17u
#define SD_SPI_CMD24     24u
#define SD_SPI_ACMD41    41u
#define SD_SPI_CMD55     55u
#define SD_SPI_CMD58     58u

#define SD_PWR_ON_SETTLE_MS      220u
#define SD_PWR_OFF_DISCHARGE_MS  150u
#define SD_AFTER_CMD0_SETTLE_MS  5u
#define SD_ACMD41_POLL_MS        15u
#define SD_ACMD41_TIMEOUT_MS     1200u
#define SD_WRITE_BUSY_TIMEOUT_MS 500u
#define SD_CD_DEBOUNCE_MS        100u
#define SD_NO_CARD_RETRY_MS      3000u
#define SD_ERROR_RETRY_MS        10000u

typedef enum {
    SD_STATE_IDLE = 0,
    SD_STATE_PWR_OFF_WAIT,
    SD_STATE_PWR_ON_WAIT,
    SD_STATE_INIT_CMD0,
    SD_STATE_INIT_CMD8,
    SD_STATE_INIT_WAIT_READY,
    SD_STATE_INIT_OCR_CSD
} sd_task_state_t;

static sd_task_state_t s_state = SD_STATE_IDLE;
static uint32_t        s_state_tick = 0u;
static uint32_t        s_sub_tick = 0u;

static uint16_t        s_status = SD_STATUS_NO_CARD;
static uint8_t         s_spi_fast = 0u;
static uint8_t         s_card_ready_fs = 0u;
static uint32_t        s_init_generation = 0u;
static uint8_t         s_is_sdv2 = 0u;
static uint8_t         s_trying_mmc = 0u;
static uint8_t         s_illegal_acmd_cnt = 0u;
static uint8_t         s_acmd_attempt_cnt = 0u;
static uint8_t         s_block_addr = 0u;

static uint32_t        s_total_sectors = 0u;
static uint32_t        s_capacity_mb = 0u;

static uint8_t         s_cd_stable = 1u;
static uint8_t         s_cd_raw_last = 1u;
static uint32_t        s_cd_change_tick = 0u;
static uint32_t        s_idle_retry_tick = 0u;

static uint8_t sd_calc_crc7_byte(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0u;
    for (uint8_t i = 0u; i < len; i++) {
        uint8_t d = data[i];
        for (uint8_t b = 0u; b < 8u; b++) {
            crc <<= 1u;
            if (((d ^ crc) & 0x80u) != 0u) {
                crc ^= 0x09u;
            }
            d <<= 1u;
        }
    }
    return (uint8_t)((crc << 1u) | 0x01u);
}

static inline void sd_fast_half_delay(void)
{
    for (volatile uint32_t n = 0u; n < 14u; n++) {
        __NOP();
    }
}

static uint8_t sd_spi_xfer_slow(uint8_t tx)
{
    uint8_t rx = 0u;
    for (uint8_t mask = 0x80u; mask != 0u; mask >>= 1u) {
        if ((tx & mask) != 0u) {
            SD_MOSI_HIGH();
        } else {
            SD_MOSI_LOW();
        }
        CyDelayUs(4u);
        SD_SCK_HIGH();
        CyDelayUs(4u);
        if (SD_MISO_READ() != 0u) {
            rx |= mask;
        }
        SD_SCK_LOW();
    }
    return rx;
}

static uint8_t sd_spi_xfer_fast(uint8_t tx)
{
    uint8_t rx = 0u;
    for (uint8_t mask = 0x80u; mask != 0u; mask >>= 1u) {
        if ((tx & mask) != 0u) {
            SD_MOSI_HIGH();
        } else {
            SD_MOSI_LOW();
        }
        sd_fast_half_delay();
        SD_SCK_HIGH();
        sd_fast_half_delay();
        if (SD_MISO_READ() != 0u) {
            rx |= mask;
        }
        SD_SCK_LOW();
    }
    return rx;
}

static inline uint8_t sd_spi_xfer(uint8_t tx)
{
    return s_spi_fast ? sd_spi_xfer_fast(tx) : sd_spi_xfer_slow(tx);
}

static inline uint8_t sd_spi_rx(void)
{
    return sd_spi_xfer(0xFFu);
}

static void sd_deselect(void)
{
    SD_MOSI_HIGH();
    (void)sd_spi_rx();
    SD_CS_HIGH();
    (void)sd_spi_rx();
    (void)sd_spi_rx();
}

static bool sd_wait_ready(uint32_t max_bytes)
{
    for (uint32_t i = 0u; i < max_bytes; i++) {
        if (sd_spi_rx() == 0xFFu) {
            return true;
        }
    }
    return false;
}

static uint8_t sd_send_cmd_cs_already_low(uint8_t cmd, uint32_t arg)
{
    uint8_t frame[5];
    uint8_t r1 = 0xFFu;

    frame[0] = (uint8_t)(0x40u | (cmd & 0x3Fu));
    frame[1] = (uint8_t)(arg >> 24);
    frame[2] = (uint8_t)(arg >> 16);
    frame[3] = (uint8_t)(arg >> 8);
    frame[4] = (uint8_t)(arg & 0xFFu);
    uint8_t crc = sd_calc_crc7_byte(frame, 5u);

    SD_CS_LOW();
    SD_MOSI_HIGH();
    (void)sd_spi_rx();
    (void)sd_spi_rx();

    for (uint8_t i = 0u; i < 5u; i++) {
        (void)sd_spi_xfer(frame[i]);
    }
    (void)sd_spi_xfer(crc);

    for (uint8_t n = 0u; n < 16u; n++) {
        r1 = sd_spi_rx();
        if ((r1 & 0x80u) == 0u) {
            break;
        }
    }
    return r1;
}

static uint8_t sd_send_cmd_keep_cs(uint8_t cmd, uint32_t arg)
{
    uint8_t frame[5];
    uint8_t r1 = 0xFFu;

    frame[0] = (uint8_t)(0x40u | (cmd & 0x3Fu));
    frame[1] = (uint8_t)(arg >> 24);
    frame[2] = (uint8_t)(arg >> 16);
    frame[3] = (uint8_t)(arg >> 8);
    frame[4] = (uint8_t)(arg & 0xFFu);
    uint8_t crc = sd_calc_crc7_byte(frame, 5u);

    SD_CS_HIGH();
    SD_MOSI_HIGH();
    (void)sd_spi_rx();

    SD_CS_LOW();
    (void)sd_spi_rx();

    if (cmd != SD_SPI_CMD0) {
        uint32_t wait_cnt = s_spi_fast ? 500u : 24u;
        (void)sd_wait_ready(wait_cnt);
    }

    for (uint8_t i = 0u; i < 5u; i++) {
        (void)sd_spi_xfer(frame[i]);
    }
    (void)sd_spi_xfer(crc);

    if (cmd == SD_SPI_CMD12) {
        (void)sd_spi_rx();
    }

    for (uint8_t n = 0u; n < 16u; n++) {
        r1 = sd_spi_rx();
        if ((r1 & 0x80u) == 0u) {
            break;
        }
    }
    return r1;
}

static bool sd_receive_data_block(uint8_t *buf, uint16_t len)
{
    uint8_t token = 0xFFu;

    for (uint32_t i = 0u; i < 4000u; i++) {
        token = sd_spi_rx();
        if (token != 0xFFu) {
            break;
        }
    }

    if (token != 0xFEu) {
        return false;
    }

    for (uint16_t i = 0u; i < len; i++) {
        buf[i] = sd_spi_rx();
    }

    (void)sd_spi_rx();
    (void)sd_spi_rx();
    return true;
}

static uint32_t sd_lba_to_arg(uint32_t lba)
{
    return s_block_addr ? lba : (lba * 512UL);
}

static bool sd_read_sector512(uint32_t lba, uint8_t *buf)
{
    uint8_t r1 = sd_send_cmd_keep_cs(SD_SPI_CMD17, sd_lba_to_arg(lba));
    if (r1 != 0x00u) {
        sd_deselect();
        return false;
    }

    bool ok = sd_receive_data_block(buf, 512u);
    sd_deselect();
    return ok;
}

static bool sd_write_sector512_cooperative(uint32_t lba, const uint8_t *buf)
{
    uint8_t r1 = sd_send_cmd_keep_cs(SD_SPI_CMD24, sd_lba_to_arg(lba));
    if (r1 != 0x00u) {
        sd_deselect();
        return false;
    }

    (void)sd_spi_rx();
    (void)sd_spi_xfer(0xFEu);

    for (uint16_t i = 0u; i < 512u; i++) {
        (void)sd_spi_xfer(buf[i]);
    }

    (void)sd_spi_rx();
    (void)sd_spi_rx();

    uint8_t resp = sd_spi_rx();
    if ((resp & 0x1Fu) != 0x05u) {
        sd_deselect();
        return false;
    }

    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < SD_WRITE_BUSY_TIMEOUT_MS) {
        if (sd_wait_ready(32u)) {
            sd_deselect();
            return true;
        }
        ModbusSlaveComp_Run();
        Wdt_Reset();
    }

    sd_deselect();
    return false;
}

static void sd_gpio_config_active(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SD_RST_GPIO_Port, SD_RST_Pin, GPIO_PIN_RESET); /* PD9 = LOW -> Q3 ON (3V3_SD) */

    gpio.Pin   = SD_CS_Pin | SD_RST_Pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOD, &gpio);

    HAL_GPIO_WritePin(SD_DI_GPIO_Port, SD_DI_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SD_SCLK_GPIO_Port, SD_SCLK_Pin, GPIO_PIN_RESET);

    gpio.Pin   = SD_DI_Pin | SD_SCLK_Pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin   = SD_DO_Pin | SD_CD_Pin;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
}

static void sd_finish_init(uint16_t status)
{
    SD_SCK_LOW();
    SD_MOSI_HIGH();
    SD_CS_HIGH();

    s_status = status;
    if (status == SD_STATUS_READY) {
        s_card_ready_fs = 1u;
        s_init_generation++;
        if (s_init_generation == 0u) {
            s_init_generation = 1u;
        }
    } else {
        s_card_ready_fs = 0u;
    }

    s_state           = SD_STATE_IDLE;
    s_idle_retry_tick = HAL_GetTick();
}

static void sd_begin_init(void)
{
    s_card_ready_fs    = 0u;
    s_spi_fast         = 0u;
    s_is_sdv2          = 0u;
    s_trying_mmc       = 0u;
    s_illegal_acmd_cnt = 0u;
    s_acmd_attempt_cnt = 0u;
    s_block_addr       = 0u;
    s_total_sectors    = 0u;
    s_capacity_mb      = 0u;
    s_status           = SD_STATUS_BUSY;

    sd_gpio_config_active();
    s_state      = SD_STATE_PWR_ON_WAIT;
    s_state_tick = HAL_GetTick();
}

static bool sd_quick_probe_card_present(void)
{
    s_spi_fast = 0u;
    SD_CS_HIGH();
    SD_MOSI_HIGH();
    for (uint8_t i = 0u; i < 12u; i++) {
        (void)sd_spi_rx();
    }
    uint8_t r1 = sd_send_cmd_keep_cs(SD_SPI_CMD0, 0UL);
    sd_deselect();
    return (r1 != 0xFFu);
}

void SDCard_Init(void)
{
    sd_gpio_config_active();

    s_cd_raw_last    = SD_CD_READ();
    s_cd_stable      = s_cd_raw_last;
    s_cd_change_tick = HAL_GetTick();

    sd_begin_init();
}

bool SDCard_IsBusy(void)
{
    return (s_state != SD_STATE_IDLE);
}

uint16_t SDCard_GetStatus(void)
{
    return s_status;
}

uint32_t SDCard_GetCapacityMB(void)
{
    return s_capacity_mb;
}

bool SDCard_IsReadyForFs(void)
{
    return (s_state == SD_STATE_IDLE) && (s_card_ready_fs != 0u) && (s_total_sectors > 0u);
}

uint32_t SDCard_GetInitGeneration(void)
{
    return s_init_generation;
}

uint32_t SDCard_GetTotalSectors(void)
{
    return s_total_sectors;
}

bool SDCard_ReadBlocks(uint32_t lba, uint8_t *buf, uint32_t count)
{
    if (!SDCard_IsReadyForFs() || (buf == NULL) || (count == 0u)) {
        return false;
    }

    s_spi_fast = 1u;
    for (uint32_t i = 0u; i < count; i++) {
        if (!sd_read_sector512(lba + i, buf + (i * 512UL))) {
            s_card_ready_fs   = 0u;
            s_status          = SD_STATUS_NO_CARD;
            s_idle_retry_tick = HAL_GetTick();
            return false;
        }
        if ((i & 3u) == 3u) {
            ModbusSlaveComp_Run();
        }
    }
    return true;
}

bool SDCard_WriteBlocks(uint32_t lba, const uint8_t *buf, uint32_t count)
{
    if (!SDCard_IsReadyForFs() || (buf == NULL) || (count == 0u)) {
        return false;
    }

    s_spi_fast = 1u;
    for (uint32_t i = 0u; i < count; i++) {
        if (!sd_write_sector512_cooperative(lba + i, buf + (i * 512UL))) {
            s_card_ready_fs   = 0u;
            s_status          = SD_STATUS_NO_CARD;
            s_idle_retry_tick = HAL_GetTick();
            return false;
        }
    }
    return true;
}

bool SDCard_Sync(void)
{
    if (!SDCard_IsReadyForFs()) {
        return false;
    }
    s_spi_fast = 1u;
    SD_CS_LOW();
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < SD_WRITE_BUSY_TIMEOUT_MS) {
        if (sd_wait_ready(32u)) {
            sd_deselect();
            return true;
        }
        ModbusSlaveComp_Run();
        Wdt_Reset();
    }
    sd_deselect();
    return false;
}

void SDCard_NotifyFsWriteOk(void)
{
    if (s_card_ready_fs != 0u) {
        s_status = SD_STATUS_READY;
    }
}

void SDCard_Task(void)
{
    const uint32_t now = HAL_GetTick();

    {
        uint8_t cd_now = SD_CD_READ();
        if (cd_now != s_cd_raw_last) {
            s_cd_raw_last    = cd_now;
            s_cd_change_tick = now;
        } else if ((cd_now != s_cd_stable) && ((now - s_cd_change_tick) >= SD_CD_DEBOUNCE_MS)) {
            s_cd_stable = cd_now;
            if (s_state == SD_STATE_IDLE) {
                sd_begin_init();
                return;
            }
        }
    }

    switch (s_state) {
    case SD_STATE_IDLE:
        if ((s_status == SD_STATUS_NO_CARD) &&
            ((now - s_idle_retry_tick) >= SD_NO_CARD_RETRY_MS)) {
            s_idle_retry_tick = now;
            if (sd_quick_probe_card_present()) {
                sd_begin_init();
            }
        } else if ((s_status == SD_STATUS_ERROR) &&
                   ((now - s_idle_retry_tick) >= SD_ERROR_RETRY_MS)) {
            /* Tự ngắt nguồn 3V3_SD (PD9=HIGH -> Q3 OFF) xả tụ 150 ms rồi khởi tạo lại thẻ */
            s_card_ready_fs = 0u;
            s_status        = SD_STATUS_BUSY;
            SD_CS_LOW();
            SD_MOSI_LOW();
            SD_SCK_LOW();
            HAL_GPIO_WritePin(SD_RST_GPIO_Port, SD_RST_Pin, GPIO_PIN_SET);
            s_state      = SD_STATE_PWR_OFF_WAIT;
            s_state_tick = now;
        }
        break;

    case SD_STATE_PWR_OFF_WAIT:
        if ((now - s_state_tick) >= SD_PWR_OFF_DISCHARGE_MS) {
            sd_begin_init();
        }
        break;

    case SD_STATE_PWR_ON_WAIT:
        if ((now - s_state_tick) >= SD_PWR_ON_SETTLE_MS) {
            s_state = SD_STATE_INIT_CMD0;
        }
        break;

    case SD_STATE_INIT_CMD0:
    {
        s_spi_fast = 0u;
        SD_CS_HIGH();
        SD_MOSI_HIGH();

        for (uint8_t i = 0u; i < 20u; i++) {
            (void)sd_spi_rx();
        }

        uint8_t r1 = 0xFFu;
        bool saw_non_ff = false;
        for (uint8_t attempt = 0u; attempt < 5u; attempt++) {
            r1 = sd_send_cmd_keep_cs(SD_SPI_CMD0, 0UL);
            sd_deselect();
            if (r1 == 0x01u) {
                break;
            }
            if (r1 != 0xFFu) {
                saw_non_ff = true;
            }
        }

        if (r1 != 0x01u) {
            sd_finish_init((!saw_non_ff && (r1 == 0xFFu)) ? SD_STATUS_NO_CARD : SD_STATUS_ERROR);
            break;
        }

        s_state      = SD_STATE_INIT_CMD8;
        s_state_tick = now;
        break;
    }

    case SD_STATE_INIT_CMD8:
    {
        if ((now - s_state_tick) < SD_AFTER_CMD0_SETTLE_MS) {
            break;
        }

        s_is_sdv2          = 0u;
        s_trying_mmc       = 0u;
        s_illegal_acmd_cnt = 0u;
        s_acmd_attempt_cnt = 0u;

        for (uint8_t attempt = 0u; attempt < 3u; attempt++) {
            uint8_t r1 = sd_send_cmd_keep_cs(SD_SPI_CMD8, 0x000001AAUL);
            if (r1 == 0x01u) {
                uint8_t r7[4];
                r7[0] = sd_spi_rx();
                r7[1] = sd_spi_rx();
                r7[2] = sd_spi_rx();
                r7[3] = sd_spi_rx();
                sd_deselect();
                if ((r7[2] == 0x01u) && (r7[3] == 0xAAu)) {
                    s_is_sdv2 = 1u;
                }
                break;
            }
            sd_deselect();
            if ((r1 & 0x04u) != 0u) {
                break;
            }
        }

        s_state      = SD_STATE_INIT_WAIT_READY;
        s_state_tick = now;
        s_sub_tick   = now - SD_ACMD41_POLL_MS;
        break;
    }

    case SD_STATE_INIT_WAIT_READY:
    {
        if ((now - s_sub_tick) < SD_ACMD41_POLL_MS) {
            break;
        }
        s_sub_tick = now;

        uint8_t r1 = 0xFFu;
        s_acmd_attempt_cnt++;

        if (!s_trying_mmc) {
            uint8_t r55;
            if ((s_acmd_attempt_cnt & 1u) != 0u) {
                r55 = sd_send_cmd_keep_cs(SD_SPI_CMD55, 0UL);
                sd_deselect();
            } else {
                r55 = sd_send_cmd_cs_already_low(SD_SPI_CMD55, 0UL);
            }

            if (r55 <= 0x01u) {
                uint32_t hcs_arg = s_is_sdv2 ? 0x40000000UL : 0x00000000UL;
                if ((s_acmd_attempt_cnt & 1u) != 0u) {
                    r1 = sd_send_cmd_keep_cs(SD_SPI_ACMD41, hcs_arg);
                } else {
                    r1 = sd_send_cmd_cs_already_low(SD_SPI_ACMD41, hcs_arg);
                }
                sd_deselect();

                if ((r1 & 0x04u) != 0u) {
                    s_illegal_acmd_cnt++;
                }
            } else {
                sd_deselect();
                if ((r55 & 0x04u) != 0u) {
                    s_illegal_acmd_cnt++;
                }
            }

            if (!s_is_sdv2 && (s_illegal_acmd_cnt >= 3u)) {
                s_trying_mmc = 1u;
            }
        } else {
            r1 = sd_send_cmd_keep_cs(SD_SPI_CMD1, 0UL);
            sd_deselect();
        }

        if (r1 == 0x00u) {
            s_state = SD_STATE_INIT_OCR_CSD;
            break;
        }

        if ((now - s_state_tick) >= SD_ACMD41_TIMEOUT_MS) {
            sd_finish_init(SD_STATUS_ERROR);
        }
        break;
    }

    case SD_STATE_INIT_OCR_CSD:
    {
        uint8_t r1 = sd_send_cmd_keep_cs(SD_SPI_CMD58, 0UL);
        if (r1 != 0x00u) {
            sd_deselect();
            sd_finish_init(SD_STATUS_ERROR);
            break;
        }

        uint32_t ocr = ((uint32_t)sd_spi_rx() << 24) |
                       ((uint32_t)sd_spi_rx() << 16) |
                       ((uint32_t)sd_spi_rx() << 8)  |
                       ((uint32_t)sd_spi_rx());
        sd_deselect();

        s_block_addr = (!s_trying_mmc && ((ocr & 0x40000000UL) != 0UL)) ? 1u : 0u;

        if (!s_block_addr) {
            r1 = sd_send_cmd_keep_cs(SD_SPI_CMD16, 512UL);
            sd_deselect();
            if (r1 != 0x00u) {
                sd_finish_init(SD_STATUS_ERROR);
                break;
            }
        }

        s_spi_fast = 1u;

        uint8_t csd[16];
        r1 = sd_send_cmd_keep_cs(SD_SPI_CMD9, 0UL);
        bool csd_ok = (r1 == 0x00u) && sd_receive_data_block(csd, 16u);
        sd_deselect();

        if (!csd_ok) {
            sd_finish_init(SD_STATUS_ERROR);
            break;
        }

        uint8_t csd_ver = (uint8_t)((csd[0] >> 6) & 0x03u);
        if (csd_ver == 1u) {
            uint32_t c_size = (((uint32_t)csd[7] & 0x3FUL) << 16) |
                              ((uint32_t)csd[8] << 8) |
                              ((uint32_t)csd[9]);
            s_total_sectors = (c_size + 1UL) * 1024UL;
            s_capacity_mb   = (c_size + 1UL) / 2UL;
        } else {
            uint32_t read_bl_len = (uint32_t)(csd[5] & 0x0Fu);
            uint32_t c_size      = (((uint32_t)csd[6] & 0x03UL) << 10) |
                                   ((uint32_t)csd[7] << 2) |
                                   (((uint32_t)csd[8] >> 6) & 0x03UL);
            uint32_t c_size_mult = (((uint32_t)csd[9] & 0x03UL) << 1) |
                                   (((uint32_t)csd[10] >> 7) & 0x01UL);
            uint64_t cap_bytes   = (uint64_t)(c_size + 1UL) << (c_size_mult + read_bl_len + 2u);
            s_total_sectors      = (uint32_t)(cap_bytes >> 9);
            s_capacity_mb        = (uint32_t)(cap_bytes >> 20);
        }

        sd_finish_init(SD_STATUS_READY);
        break;
    }

    default:
        s_state = SD_STATE_IDLE;
        break;
    }
}
