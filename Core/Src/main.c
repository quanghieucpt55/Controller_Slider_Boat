/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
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
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Can_Slider.h"
#include "Led_Error.h"
#include "VCU_State.h"
#include "boat_log.h"
#include "clock.h"
#include "dwt_delay.h"
#include "extern_flash.h"
#include "extern_rom.h"
#include "gnss_uart_dma.h"
#include "imd.h"
#include "jikong_can.h"
#include "modbus_rtu_interface.h"
#include "modbus_slave_comp.h"
#include "mppt_master.h"
#include "network.h"
#include "realtime.h"
#include "sd_logger.h"
#include "event_sync.h"
#include "sdcard_spi.h"
#include "sim.h"
#include "swconfig.h"
#include "system_update.h"
#include "trip_manager.h"
#include "wdt.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

I2C_HandleTypeDef hi2c1;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart3_rx;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN1_Init(void);
static void MX_CAN2_Init(void);
static void MX_IWDG_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_I2C1_Init(void);

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
 * Ngay sau reset chân còn Hi-Z → kéo sớm Ctr_Out về LOW (OFF),
 * EN_POS/EN_NEG (active-LOW) về HIGH (OFF) để relay không bị kích nhầm.
 */
static void Early_RelaySafeInit(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOCEN;
  (void)RCC->AHB1ENR;

  /* PE2..PE6 = output PP, write 0 */
  GPIOE->MODER = (GPIOE->MODER & ~0x3FF0u) | 0x1550u;
  GPIOE->OTYPER &= ~(0x7Cu);
  GPIOE->PUPDR &= ~0x3FF0u;
  GPIOE->BSRR = (0x7Cu << 16);

  /* PC10/PC11 EN OFF=HIGH; PC13 Ctr_Out1 OFF=LOW */
  GPIOC->MODER = (GPIOC->MODER & ~((3u << 20) | (3u << 22) | (3u << 26))) |
                 ((1u << 20) | (1u << 22) | (1u << 26));
  GPIOC->OTYPER &= ~((1u << 10) | (1u << 11) | (1u << 13));
  GPIOC->PUPDR &= ~((3u << 20) | (3u << 22) | (3u << 26));
  GPIOC->BSRR = (1u << 10) | (1u << 11) | ((1u << 13) << 16);
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */
  Early_RelaySafeInit();
  /* USER CODE END 1 */

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* GPIO relay trước — không delay khi chân còn nổi */
  MX_GPIO_Init();
  Early_RelaySafeInit();
  SystemUpdate_Init();
  HAL_Delay(200);
  CyDelay_Init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals (IWDG bật sau khi init xong) */
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_TIM2_Init();
  MX_USART6_UART_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  /* IMD: ADS1115 trên I2C1 (PB8/PB9) — tự khôi phục bus và dò lại nếu chưa thấy */
  if (hi2c1.Instance != NULL && hi2c1.State == HAL_I2C_STATE_READY) {
    IMD_Init(&hi2c1);
  }

  /* Modbus RTU Slave (A1/B1 YPC) & MPPT RS485 Master/Sniffer (A2/B2) */
  ModbusRTU_UartInit();
  ModbusSlaveComp_Init();
  MpptMaster_Init(&huart1);
  ClockTimer_Init();

  /* Ghi nhận nguyên nhân reset STM32 TRƯỚC khi xóa cờ RCC->CSR */
  {
    uint16_t rst_mask = 0u;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  rst_mask |= EVT_RESET_PIN;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  rst_mask |= EVT_RESET_POR;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  rst_mask |= EVT_RESET_SFT;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) rst_mask |= EVT_RESET_IWDG;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) rst_mask |= EVT_RESET_WWDG;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) rst_mask |= EVT_RESET_LPWR;
    EventSync_SetResetReason(rst_mask);
  }

  /* MicroSD & FatFs Logger khởi tạo sớm để ghi trọn vẹn sự kiện từ lúc boot */
  SDCard_Init();
  SDLogger_Init();
  EventSync_Init(NULL, SDLogger_GetEventStorageOps());
  TelemBackfill_Init(NULL, SDLogger_GetTelemBackfillStorageOps());

  /* GPS L70: USART3 DMA circular */
  (void)GNSS_UART_DMA_Start(GNSS_UART_HANDLE);

  ExRom_Init();
  Flash_Init();
  RealTime_Init();
  BoatEventLog_Init();
  Network_Init();
  Sim_Init();

  /* CAN1 PD0/PD1: Driver ; CAN2 PB5/PB6: BMS.
   * Thiếu/hỏng transceiver chỉ ghi nhận lỗi, vẫn boot để Modbus/LED hoạt động. */
  Can_Slider_Init(&hcan1);
  BMS_Jikong_Init(&hcan2);
  (void)HAL_CAN_Start(&hcan1);
  (void)HAL_CAN_Start(&hcan2);

  VCU_StateInit();
  TripManager_Init(NULL, SDLogger_GetTripStorageOps());
  MX_IWDG_Init();
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    Wdt_Reset();

    /* Modbus ưu tiên đầu vòng — tránh timeout khi task khác chậm */
    ModbusSlaveComp_Run();

    /* GPS */
    GNSS_UART_DMA_Task();
    BoatGPS_Task();

    /* MicroSD logger */
    SDCard_Task();
    SDLogger_Task();
    ModbusSlaveComp_Run();

    ClockTimer_Run();
    Realtime_Run();

    IMD_Task();
    MpptMaster_Task();
    ModbusSlaveComp_Run();

    VCU_StateTask();
    BoatTrip_MainTask();
    led_process();

    SystemUpdate_Run();
    BoatEventUpdate();
    Sim_Work();
    Network_Supervision();
    ModbusSlaveComp_Run();

    /* Heartbeat ~2Hz trên LED_GREEN PB1 (nhường PB1 cho Led_Error khi đang có
     * lỗi cần nháy mã) */
    {
      static uint32_t hb_tick = 0u;
      static uint8_t hb_on = 0u;
      if ((HAL_GetTick() - hb_tick) >= 250u) {
        hb_tick = HAL_GetTick();
        hb_on ^= 1u;
        if (led_error_ctrl.error_count == 0u) {
          HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin,
                            hb_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
      }
    }
    /* USER CODE END WHILE */
  }
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType =
      RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief CAN1 Initialization Function (Driver: PD0 RX / PD1 TX)
 */
static void MX_CAN1_Init(void) {
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 12;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief CAN2 Initialization Function (BMS: PB5 RX / PB6 TX)
 */
static void MX_CAN2_Init(void) {
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 12;
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan2.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = ENABLE;
  hcan2.Init.AutoWakeUp = DISABLE;
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  hcan2.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief I2C1 Initialization Function — IMD ADS1115 (PB8 SCL / PB9 SDA)
 * Không Error_Handler: nếu I2C1 lỗi thì chỉ bỏ qua khối IMD.
 */
static void MX_I2C1_Init(void) {
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
    hi2c1.Instance = NULL; /* bỏ qua IMD nếu I2C1 không khởi tạo được */
  }
}

/**
 * @brief IWDG Initialization Function
 */
static void MX_IWDG_Init(void) {
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
  hiwdg.Init.Reload = 467;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief TIM2 Initialization Function
 */
static void MX_TIM2_Init(void) {
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief USART1 Initialization Function (RS485 A2/B2 MPPT: PA9 TX / PA10 RX, 2400 8N1)
 */
static void MX_USART1_UART_Init(void) {
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 2400;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief USART2 Initialization Function (RS485 Modbus: PD5 TX / PD6 RX)
 */
static void MX_USART2_UART_Init(void) {
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief USART3 Initialization Function (GPS L70: PB10 TX / PB11 RX)
 */
static void MX_USART3_UART_Init(void) {
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief USART6 Initialization Function (SIM 4G: PC6 TX / PC7 RX)
 */
static void MX_USART6_UART_Init(void) {
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void) {
  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA1_Stream1 (USART3_RX GPS) — ưu tiên thấp hơn CAN/Modbus/SIM */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
}

/**
 * @brief GPIO Initialization Function
 */
static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /* Mức mặc định đầu ra — PE15 (GPS_RST) LOW để GPS hoạt động bình thường */
  HAL_GPIO_WritePin(GPIOE,
                    GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
                        GPIO_PIN_6 | SCK_RTC_Pin | SDA_RTC_Pin | RST_RTC_Pin |
                        GPS_RST_Pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, SOFT_I2C_SCL_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, SOFT_I2C_SDA_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, LED_RED_Pin | LED_GREEN_Pin, GPIO_PIN_RESET);

  /* SD_CS (PD8, active-LOW) = HIGH; SD_RST (PD9) = LOW (cấp nguồn 3V3_SD);
   * PD15 = SIM_PWR_EN luôn HIGH */
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_8, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(PWR_KEY_GPIO_Port, PWR_KEY_Pin, GPIO_PIN_SET);

  /* Ctr_Out_2..6: PE6 PE5 PE4 PE3 PE2 — OUTPUT */
  GPIO_InitStruct.Pin =
      GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* PE1 (NC): input pull-up chống trôi */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* Digital_Input_1..2 (PC5, PC4) và Digital_Input_3..8 (PA7..PA4, PA2, PA1) */
  GPIO_InitStruct.Pin = DIGITAL_IN_1_Pin | DIGITAL_IN_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = DIGITAL_IN_3_Pin | DIGITAL_IN_4_Pin | DIGITAL_IN_5_Pin |
                        DIGITAL_IN_6_Pin | DIGITAL_IN_7_Pin | DIGITAL_IN_8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* Ctr_Out_1 = PC13 LOW; IMD EN_POS/EN_NEG PC10/PC11 active-LOW → OFF = HIGH */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10 | GPIO_PIN_11, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* LED_RED (PB0) & LED_GREEN (PB1) — PB2 (BOOT1) không dùng làm Output */
  GPIO_InitStruct.Pin = LED_RED_Pin | LED_GREEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* MicroSD Software SPI: PB13 (MOSI) = HIGH, PB14 (SCK) = LOW;
   * PB12 (MISO) & PB15 (Card Detect) input pull-up */
  HAL_GPIO_WritePin(GPIOB, SD_DI_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, SD_SCLK_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = SD_DI_Pin | SD_SCLK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = SD_DO_Pin | SD_CD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* SD_CS PD8 (HIGH), SD_RST PD9 (LOW = cấp nguồn 3V3_SD) */
  GPIO_InitStruct.Pin = SD_CS_Pin | SD_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* Buttons PD11/12/13: input */
  GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* PD15 = SIM_PWR_EN (EN AP64352) luôn HIGH */
  GPIO_InitStruct.Pin = PWR_KEY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(PWR_KEY_GPIO_Port, &GPIO_InitStruct);

  /* EEPROM soft-I2C: SDA = PA8, SCL = PC9 */
  GPIO_InitStruct.Pin = SOFT_I2C_SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(SOFT_I2C_SDA_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = SOFT_I2C_SCL_Pin;
  HAL_GPIO_Init(SOFT_I2C_SCL_GPIO_Port, &GPIO_InitStruct);

  /* DS1302 RTC: SCK = PE12, SDA = PE13, RST = PE14 */
  GPIO_InitStruct.Pin = SCK_RTC_Pin | SDA_RTC_Pin | RST_RTC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* GPS_RST trên PE15 (qua NPN C1815 đảo logic: LOW = GPS chạy, HIGH = RESET) */
  HAL_GPIO_WritePin(GPS_RST_GPIO_Port, GPS_RST_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPS_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPS_RST_GPIO_Port, &GPIO_InitStruct);

  /* W25Q16 soft-SPI pins được khởi tạo trong SoftSpiFlash_InitPins() */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
