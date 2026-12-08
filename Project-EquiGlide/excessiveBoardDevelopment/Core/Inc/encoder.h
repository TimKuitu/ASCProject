#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"
#include <stdbool.h>

/* MG310 Hall, 1:20 gearbox, TIM2 TI12: 10641 counts over 10 output shaft turns. */
#define ENCODER_CPR 1064.1f

/* 实测 TB6612 正转对应 AB 00 -> 10 -> 11 -> 01 -> 00，取 -1 使累计计数递增。 */
#ifndef ENCODER_DIRECTION_SIGN
#define ENCODER_DIRECTION_SIGN (-1)
#endif

HAL_StatusTypeDef Encoder_Init(void);
/* Call often enough that the net change between reads is within +/-32767. */
int64_t Encoder_GetCount(void);
/* Calculate signed output shaft RPM from the actual sample interval. */
float Encoder_CalculateRPM(int64_t delta_count, uint32_t elapsed_ms);
uint8_t Encoder_GetABState(void);
/* Returns and clears the invalid-transition flag for the report interval. */
bool Encoder_TakeInvalidTransition(void);

#endif
