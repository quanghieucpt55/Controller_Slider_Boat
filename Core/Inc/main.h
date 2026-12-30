/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
extern CAN_HandleTypeDef hcan1;  /* Driver: PD0=RX, PD1=TX */
extern CAN_HandleTypeDef hcan2;  /* BMS: PB5=RX, PB6=TX */
extern UART_HandleTypeDef huart1; /* RS485 MPPT (A2/B2): PA9=TX, PA10=RX */
extern UART_HandleTypeDef huart2; /* RS485 Modbus (A1/B1): PD5=TX, PD6=RX */
extern UART_HandleTypeDef huart6; /* SIM 4G: PC6=TX, PC7=RX */
extern UART_HandleTypeDef huart3; /* GPS L70: PB10=TX, PB11=RX */
extern I2C_HandleTypeDef hi2c1;   /* IMD ADS1115: PB8=SCL, PB9=SDA */
extern IWDG_HandleTypeDef hiwdg;
extern TIM_HandleTypeDef htim2;

#define uart_sim &huart6
#define htimer &htim2

/* GPS Handle (Quectel L70 trên USART3 PB10/PB11) */
#define GNSS_UART_HANDLE (&huart3)
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* W25Q16 — soft SPI trên PE8..PE11 theo schematic (Pin 39=CS, Pin 40=CLK, Pin 41=MISO, Pin 42=MOSI) */
#define SPI_FLASH_CS_Pin GPIO_PIN_8
#define SPI_FLASH_CS_GPIO_Port GPIOE
#define SPI_FLASH_SCK_Pin GPIO_PIN_9
#define SPI_FLASH_SCK_GPIO_Port GPIOE
#define SPI_FLASH_MISO_Pin GPIO_PIN_10
#define SPI_FLASH_MISO_GPIO_Port GPIOE
#define SPI_FLASH_MOSI_Pin GPIO_PIN_11
#define SPI_FLASH_MOSI_GPIO_Port GPIOE
#define GPS_Tx_Pin GPIO_PIN_10
#define GPS_Tx_GPIO_Port GPIOB
#define GPS_Rx_Pin GPIO_PIN_11
#define GPS_Rx_GPIO_Port GPIOB
/* PD15 = EN AP64352 (active-HIGH) → 3V9_BAT_SIM. Module EC800M PWRKEY đã kéo GND trên PCB. */
#define PWR_KEY_Pin GPIO_PIN_15
#define PWR_KEY_GPIO_Port GPIOD
#define SIM_PWR_EN_Pin PWR_KEY_Pin
#define SIM_PWR_EN_GPIO_Port PWR_KEY_GPIO_Port
/* EEPROM 24C04 — net SCL_DS1307 / SDA_DS1307 (schematic) */
#define SOFT_I2C_SCL_Pin GPIO_PIN_9
#define SOFT_I2C_SCL_GPIO_Port GPIOC
#define SOFT_I2C_SDA_Pin GPIO_PIN_8
#define SOFT_I2C_SDA_GPIO_Port GPIOA
/*
 * PE15 (chân 46) nối GPS_RST_T1 -> GPS_RST_T2 (qua NPN C1815 đảo logic):
 * - PE15 = LOW  (0): GPS L70 hoạt động bình thường (mặc định).
 * - PE15 = HIGH (1): Kéo chân RESET của L70 xuống LOW.
 */
#define GPS_RST_Pin GPIO_PIN_15
#define GPS_RST_GPIO_Port GPIOE

/* DS1302 RTC theo schematic: PE12 (pin 43)=SCK_RTC, PE13 (pin 44)=SDA_RTC, PE14 (pin 45)=RST_RTC */
#define SCK_RTC_Pin GPIO_PIN_12
#define SCK_RTC_GPIO_Port GPIOE
#define SDA_RTC_Pin GPIO_PIN_13
#define SDA_RTC_GPIO_Port GPIOE
#define RST_RTC_Pin GPIO_PIN_14
#define RST_RTC_GPIO_Port GPIOE

/* MicroSD (THE NHO tầng 2 — Software SPI Mode 0, không khớp chân SPI2 cứng):
 * - PB12 (pin 51): SD_DO   (MISO / DAT0) — Input Pull-Up
 * - PB13 (pin 52): SD_DI   (MOSI / CMD)  — Output PP
 * - PB14 (pin 53): SD_SCLK (SCK  / CLK)  — Output PP
 * - PB15 (pin 54): SD_CD   (Card Detect) — Input Pull-Up
 * - PD8  (pin 55): SD_CS   (CS   / DAT3) — Output PP (active-LOW, idle HIGH)
 * - PD9  (pin 56): SD_RST  (Gate Q3 AO3401 cấp nguồn IC1 3V3_SD: LOW = ON, HIGH = OFF)
 */
#define SD_DO_Pin         GPIO_PIN_12
#define SD_DO_GPIO_Port   GPIOB
#define SD_DI_Pin         GPIO_PIN_13
#define SD_DI_GPIO_Port   GPIOB
#define SD_SCLK_Pin       GPIO_PIN_14
#define SD_SCLK_GPIO_Port GPIOB
#define SD_CD_Pin         GPIO_PIN_15
#define SD_CD_GPIO_Port   GPIOB
#define SD_CS_Pin         GPIO_PIN_8
#define SD_CS_GPIO_Port   GPIOD
#define SD_RST_Pin        GPIO_PIN_9
#define SD_RST_GPIO_Port  GPIOD

/* USER CODE BEGIN Private defines */
/* Ctr_Out (schematic): PC13, PE6, PE5, PE4, PE3, PE2 */
#define CTR_OUT_1_Pin GPIO_PIN_13
#define CTR_OUT_1_GPIO_Port GPIOC
#define CTR_OUT_2_Pin GPIO_PIN_6
#define CTR_OUT_2_GPIO_Port GPIOE
#define CTR_OUT_3_Pin GPIO_PIN_5
#define CTR_OUT_3_GPIO_Port GPIOE
#define CTR_OUT_4_Pin GPIO_PIN_4
#define CTR_OUT_4_GPIO_Port GPIOE
#define CTR_OUT_5_Pin GPIO_PIN_3
#define CTR_OUT_5_GPIO_Port GPIOE
#define CTR_OUT_6_Pin GPIO_PIN_2
#define CTR_OUT_6_GPIO_Port GPIOE

/* VCU load relays — map vào Ctr_Out (active-HIGH):
 * - Relay 6 (Ctr_Out_6 / PE2): Relay coil cho Contactor chính
 * - Relay 5 (Ctr_Out_5 / PE3): Relay cấp nguồn màn hình YPC
 * - Relay 4 (Ctr_Out_4 / PE4): Relay ngắt động cơ (Disable Motor)
 */
#define RELAY_CONTACTOR_Pin           CTR_OUT_6_Pin       /* PE2 */
#define RELAY_CONTACTOR_GPIO_Port     CTR_OUT_6_GPIO_Port
#define RELAY_YPC_Pin                 CTR_OUT_5_Pin       /* PE3 */
#define RELAY_YPC_GPIO_Port           CTR_OUT_5_GPIO_Port
#define RELAY_DISABLE_MOTOR_Pin       CTR_OUT_4_Pin       /* PE4 */
#define RELAY_DISABLE_MOTOR_GPIO_Port CTR_OUT_4_GPIO_Port

/* Khóa điện 2 nấc qua Opto PC817 (active-LOW: GPIO_PIN_RESET = ON):
 * - Nấc 1 (Digital_Input_5 / PA5): Bật relay YPC (phần cứng cấp luôn KSI)
 * - Nấc 2 (Digital_Input_6 / PA4): Nấc 1 vẫn giữ ON; đóng coil Contactor khi
 *   Nấc 1 đã ON đủ 3s
 */
#define VCU_MULTI_LEVEL_IGNITION      1
#define IGN_LEVEL1_Pin                DIGITAL_IN_5_Pin       /* PA5 */
#define IGN_LEVEL1_GPIO_Port          DIGITAL_IN_5_GPIO_Port
#define IGN_LEVEL2_Pin                DIGITAL_IN_6_Pin       /* PA4 */
#define IGN_LEVEL2_GPIO_Port          DIGITAL_IN_6_GPIO_Port

#define LED_RED_Pin GPIO_PIN_0
#define LED_RED_GPIO_Port GPIOB
#define LED_GREEN_Pin GPIO_PIN_1
#define LED_GREEN_GPIO_Port GPIOB
#define STATUS_LED_Pin LED_GREEN_Pin
#define STATUS_LED_GPIO_Port LED_GREEN_GPIO_Port

/* 8 Digital Inputs theo schematic (Pins 24, 25, 29..34) */
#define DIGITAL_IN_1_Pin       GPIO_PIN_5
#define DIGITAL_IN_1_GPIO_Port GPIOC
#define DIGITAL_IN_2_Pin       GPIO_PIN_4
#define DIGITAL_IN_2_GPIO_Port GPIOC
#define DIGITAL_IN_3_Pin       GPIO_PIN_7
#define DIGITAL_IN_3_GPIO_Port GPIOA
#define DIGITAL_IN_4_Pin       GPIO_PIN_6
#define DIGITAL_IN_4_GPIO_Port GPIOA
#define DIGITAL_IN_5_Pin       GPIO_PIN_5
#define DIGITAL_IN_5_GPIO_Port GPIOA
#define DIGITAL_IN_6_Pin       GPIO_PIN_4
#define DIGITAL_IN_6_GPIO_Port GPIOA
#define DIGITAL_IN_7_Pin       GPIO_PIN_2
#define DIGITAL_IN_7_GPIO_Port GPIOA
#define DIGITAL_IN_8_Pin       GPIO_PIN_1
#define DIGITAL_IN_8_GPIO_Port GPIOA

/* IMD EN_POS/EN_NEG — schematic PC10/PC11 (KHÔNG dùng Ctr_Out) */
#define RELAY_POS_Pin GPIO_PIN_10
#define RELAY_POS_GPIO_Port GPIOC
#define RELAY_NEG_Pin GPIO_PIN_11
#define RELAY_NEG_GPIO_Port GPIOC

/* Mạch tầng 1/2: EN_POS/EN_NEG = PC10/PC11 active-LOW — bật drive để đo Riso */
#ifndef IMD_DRIVE_EN_RELAYS
#define IMD_DRIVE_EN_RELAYS 1
#endif
#ifndef IMD_EN_ACTIVE_LOW
#define IMD_EN_ACTIVE_LOW 1
#endif
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
