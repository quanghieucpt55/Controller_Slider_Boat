/*
 * imd.h
 *
 * IMD (isolation monitoring) helper using ADS1115.
 */

#ifndef IMD_H
#define IMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
	bool pos_low_riso;
	bool neg_low_riso;
	bool measure_fault;
	uint32_t pos_riso_ohm;
	uint32_t neg_riso_ohm;
} imd_status_t;

void IMD_Init(I2C_HandleTypeDef *hi2c);
void IMD_Task(void);
void IMD_SetModeCmd(uint16_t mode); /* 0=auto 1=POS 2=NEG 3=OFF */
void IMD_SetEnActiveHigh(uint16_t active_high); /* 0=active-low (mặc định) 1=active-high */
uint16_t IMD_GetModeActive(void);
uint16_t IMD_GetEnGpioRaw(void); /* bit0=PC10 bit1=PC11 level */
uint32_t IMD_GetRisoPosOhm(void);
uint32_t IMD_GetRisoNegOhm(void);
uint16_t IMD_GetIsoPosMv(void);
uint16_t IMD_GetIsoNegMv(void);
uint16_t IMD_GetBasePosMv(void);
uint16_t IMD_GetBaseNegMv(void);
uint16_t IMD_GetPolePosDv(void);   /* V1 (0.1V) */
uint16_t IMD_GetPoleNegDv(void);   /* V2 (0.1V) */
uint16_t IMD_GetVpackUsedDv(void); /* Vpack dùng tính (0.1V) */
void IMD_SetVpackCmd(uint16_t vpack_dv); /* 0 = lấy BMS */
uint16_t IMD_GetVpackCmd(void);
uint16_t IMD_GetDiagFlags(void); /* bit0 init,1 pos_ok,2 neg_ok,3 mfault,4 no_vpack,5 riso_ok */
bool IMD_IsPosFault(void);
bool IMD_IsNegFault(void);
bool IMD_IsBothFault(void);
bool IMD_IsMeasureFault(void);
void IMD_GetStatus(imd_status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* IMD_H */
