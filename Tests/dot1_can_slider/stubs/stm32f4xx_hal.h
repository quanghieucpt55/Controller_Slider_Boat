/*
 * Stub stm32f4xx_hal.h cho test HOST (PC) — chỉ đủ để biên dịch firmware thật:
 *   Can_Slider.c, VCU_State.c, modbus_slave_base.c, modbus_msg_handle.c
 * KHÔNG phải mã firmware. Không nằm trong .cproject (Tests/ ngoài sourceEntries).
 */
#ifndef STUB_STM32F4XX_HAL_H
#define STUB_STM32F4XX_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#ifdef _MSC_VER
#define __attribute__(x)
#endif

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
#define ENABLE  1
#define DISABLE 0

typedef struct { volatile uint32_t IDR; volatile uint32_t ODR; } GPIO_TypeDef;
extern GPIO_TypeDef mock_gpio_port[5];
#define GPIOA (&mock_gpio_port[0])
#define GPIOB (&mock_gpio_port[1])
#define GPIOC (&mock_gpio_port[2])
#define GPIOD (&mock_gpio_port[3])
#define GPIOE (&mock_gpio_port[4])

#define GPIO_PIN_0  ((uint16_t)0x0001)
#define GPIO_PIN_1  ((uint16_t)0x0002)
#define GPIO_PIN_2  ((uint16_t)0x0004)
#define GPIO_PIN_3  ((uint16_t)0x0008)
#define GPIO_PIN_4  ((uint16_t)0x0010)
#define GPIO_PIN_5  ((uint16_t)0x0020)
#define GPIO_PIN_6  ((uint16_t)0x0040)
#define GPIO_PIN_7  ((uint16_t)0x0080)
#define GPIO_PIN_8  ((uint16_t)0x0100)
#define GPIO_PIN_9  ((uint16_t)0x0200)
#define GPIO_PIN_10 ((uint16_t)0x0400)
#define GPIO_PIN_11 ((uint16_t)0x0800)
#define GPIO_PIN_12 ((uint16_t)0x1000)
#define GPIO_PIN_13 ((uint16_t)0x2000)
#define GPIO_PIN_14 ((uint16_t)0x4000)
#define GPIO_PIN_15 ((uint16_t)0x8000)

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState st);

/* ---- CAN ---- */
typedef struct { int dummy; } CAN_TypeDef;
extern CAN_TypeDef mock_can_inst[2];
#define CAN1 (&mock_can_inst[0])
#define CAN2 (&mock_can_inst[1])
typedef struct { CAN_TypeDef *Instance; } CAN_HandleTypeDef;
typedef struct { uint32_t StdId; uint32_t ExtId; uint32_t IDE; uint32_t RTR; uint32_t DLC; uint32_t Timestamp; uint32_t FilterMatchIndex; } CAN_RxHeaderTypeDef;
typedef struct { uint32_t StdId; uint32_t ExtId; uint32_t IDE; uint32_t RTR; uint32_t DLC; uint32_t TransmitGlobalTime; } CAN_TxHeaderTypeDef;
typedef struct {
  uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
  uint32_t FilterFIFOAssignment, FilterBank, FilterMode, FilterScale, FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
#define CAN_ID_STD 0x00000000u
#define CAN_ID_EXT 0x00000004u
#define CAN_RTR_DATA 0x00000000u
#define CAN_RTR_REMOTE 0x00000002u
#define CAN_RX_FIFO0 0u
#define CAN_RX_FIFO1 1u
#define CAN_FILTERMODE_IDLIST 1u
#define CAN_FILTERMODE_IDMASK 0u
#define CAN_FILTERSCALE_32BIT 1u
#define CAN_IT_RX_FIFO0_MSG_PENDING 2u
#define CAN_IT_RX_FIFO1_MSG_PENDING 16u

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, const CAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t it);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t fifo);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t d[]);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *hdr, const uint8_t d[], uint32_t *mbx);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

/* ---- kiểu dummy cho main.h ---- */
typedef struct { int dummy; } UART_HandleTypeDef;
typedef struct { int dummy; } I2C_HandleTypeDef;
typedef struct { int dummy; } IWDG_HandleTypeDef;
typedef struct { int dummy; } TIM_HandleTypeDef;
typedef struct { int dummy; } DMA_HandleTypeDef;

/* ---- tick + ngắt ---- */
extern uint32_t mock_tick_ms;
uint32_t HAL_GetTick(void);
extern bool mock_irq_masked;
extern uint32_t mock_irq_mask_calls;
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);

/* ---- mock điều khiển/đo ---- */
extern CAN_RxHeaderTypeDef mock_rx_hdr;
extern uint8_t mock_rx_data[8];
extern uint32_t mock_rx_fill;
extern bool mock_rx_fail;
extern uint32_t mock_can_tx_count;
extern bool mock_hmi_online;

#endif
