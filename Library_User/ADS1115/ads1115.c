/*
 * ADS1115 HAL library — dùng pointer I2C (không memcpy handle)
 */
#include "stm32f4xx_hal.h"
#include "string.h"
#include "ads1115.h"

uint8_t ADS1115_devAddress = 0b1001000;
static I2C_HandleTypeDef *ADS1115_hi2c = NULL;

uint16_t ADS1115_dataRate = ADS1115_DATA_RATE_128;
uint16_t ADS1115_pga = ADS1115_PGA_TWO;
uint16_t ADS1115_port = ADS1115_MUX_AIN0;

uint8_t ADS1115_config[2];
uint8_t ADS1115_rawValue[2];
float ADS1115_voltCoef;

void ADS1115_SetAddress(uint8_t address7)
{
	ADS1115_devAddress = (uint8_t)(address7 & 0x7Fu);
}

HAL_StatusTypeDef ADS1115_Init(I2C_HandleTypeDef *handler, uint16_t setDataRate, uint16_t setPGA)
{
	if (handler == NULL) {
		return HAL_ERROR;
	}
	ADS1115_hi2c = handler;
	ADS1115_dataRate = setDataRate;
	ADS1115_pga = setPGA;

	switch (ADS1115_pga) {
	case ADS1115_PGA_TWOTHIRDS: ADS1115_voltCoef = 0.1875f; break;
	case ADS1115_PGA_ONE:       ADS1115_voltCoef = 0.125f; break;
	case ADS1115_PGA_TWO:       ADS1115_voltCoef = 0.0625f; break;
	case ADS1115_PGA_FOUR:      ADS1115_voltCoef = 0.03125f; break;
	case ADS1115_PGA_EIGHT:     ADS1115_voltCoef = 0.015625f; break;
	case ADS1115_PGA_SIXTEEN:   ADS1115_voltCoef = 0.0078125f; break;
	default:                    ADS1115_voltCoef = 0.1875f; break;
	}

	return HAL_I2C_IsDeviceReady(ADS1115_hi2c,
				     (uint16_t)(ADS1115_devAddress << 1),
				     3, ADS1115_TIMEOUT);
}

HAL_StatusTypeDef ADS1115_readSingleEnded(uint16_t muxPort, float *voltage)
{
	uint8_t waiting = 1;
	uint16_t cnt = 0;

	if (ADS1115_hi2c == NULL || voltage == NULL) {
		return HAL_ERROR;
	}

	ADS1115_config[0] = ADS1115_OS | muxPort | ADS1115_pga | ADS1115_MODE;
	ADS1115_config[1] = ADS1115_dataRate | ADS1115_COMP_MODE | ADS1115_COMP_POL |
			    ADS1115_COMP_LAT | ADS1115_COMP_QUE;

	if (HAL_I2C_Mem_Write(ADS1115_hi2c, (uint16_t)(ADS1115_devAddress << 1),
			      ADS1115_CONFIG_REG, 1, ADS1115_config, 2,
			      ADS1115_TIMEOUT) != HAL_OK) {
		return HAL_ERROR;
	}

	while (waiting) {
		if (HAL_I2C_Mem_Read(ADS1115_hi2c,
				     (uint16_t)((ADS1115_devAddress << 1) | 0x1),
				     ADS1115_CONFIG_REG, 1, ADS1115_config, 2,
				     ADS1115_TIMEOUT) != HAL_OK) {
			return HAL_ERROR;
		}
		if (ADS1115_config[0] & ADS1115_OS) {
			waiting = 0;
		}
		if (++cnt >= 25u) {
			return HAL_ERROR;
		}
	}

	if (HAL_I2C_Mem_Read(ADS1115_hi2c,
			     (uint16_t)((ADS1115_devAddress << 1) | 0x1),
			     ADS1115_CONVER_REG, 1, ADS1115_rawValue, 2,
			     ADS1115_TIMEOUT) != HAL_OK) {
		return HAL_ERROR;
	}

	*voltage = (float)(((int16_t)((ADS1115_rawValue[0] << 8) | ADS1115_rawValue[1])) *
			   ADS1115_voltCoef);
	return HAL_OK;
}

HAL_StatusTypeDef ADS1115_StartSingleEnded(uint16_t muxPort)
{
	if (ADS1115_hi2c == NULL) {
		return HAL_ERROR;
	}
	ADS1115_config[0] = ADS1115_OS | muxPort | ADS1115_pga | ADS1115_MODE;
	ADS1115_config[1] = ADS1115_dataRate | ADS1115_COMP_MODE | ADS1115_COMP_POL |
			    ADS1115_COMP_LAT | ADS1115_COMP_QUE;
	return HAL_I2C_Mem_Write(ADS1115_hi2c, (uint16_t)(ADS1115_devAddress << 1),
				 ADS1115_CONFIG_REG, 1, ADS1115_config, 2,
				 ADS1115_TIMEOUT_XFER);
}

HAL_StatusTypeDef ADS1115_ReadConversionReady(float *voltage_mv)
{
	if (ADS1115_hi2c == NULL || voltage_mv == NULL) {
		return HAL_ERROR;
	}

	if (HAL_I2C_Mem_Read(ADS1115_hi2c,
			     (uint16_t)((ADS1115_devAddress << 1) | 0x1),
			     ADS1115_CONFIG_REG, 1, ADS1115_config, 2,
			     ADS1115_TIMEOUT_XFER) != HAL_OK) {
		return HAL_ERROR;
	}

	if ((ADS1115_config[0] & ADS1115_OS) == 0u) {
		return HAL_BUSY;
	}

	if (HAL_I2C_Mem_Read(ADS1115_hi2c,
			     (uint16_t)((ADS1115_devAddress << 1) | 0x1),
			     ADS1115_CONVER_REG, 1, ADS1115_rawValue, 2,
			     ADS1115_TIMEOUT_XFER) != HAL_OK) {
		return HAL_ERROR;
	}

	*voltage_mv = (float)(((int16_t)((ADS1115_rawValue[0] << 8) | ADS1115_rawValue[1])) *
			      ADS1115_voltCoef);
	return HAL_OK;
}
