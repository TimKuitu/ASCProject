#ifndef ENCODER_TEST_H
#define ENCODER_TEST_H

#include "main.h"

/* The PD14 examples in this board's HAL projects use active-low LEDs. */
#ifndef STATUS_LED_ACTIVE_LOW
#define STATUS_LED_ACTIVE_LOW 1
#endif

/* 旧的 6 通道 VOFA 文本帧。12 通道联合调试帧启用时关闭，避免两路文本互相干扰。 */
#ifndef ENCODER_TEST_VOFA_OUTPUT
#define ENCODER_TEST_VOFA_OUTPUT 0
#endif

void EncoderTest_Init(void);
void EncoderTest_Poll(int64_t count);

#endif
