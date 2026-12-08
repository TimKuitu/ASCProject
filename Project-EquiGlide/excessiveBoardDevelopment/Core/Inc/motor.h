#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#define MOTOR_DIR_FORWARD 0U
#define MOTOR_DIR_REVERSE 1U

/* 在 MX_GPIO_Init() 和 MX_TIM3_Init() 之后调用。 */
void Motor_Init(void);
/* 有符号占空比指令，单位为百分比。 */
void Motor_SetSpeed(int16_t speed);
void Motor_Stop(void);
/* 保持运行时的占空比，待机时只设置方向引脚。 */
void Motor_SetDirection(uint8_t direction);
/* 返回有符号占空比指令，供串口监测使用。 */
int16_t Motor_GetSpeed(void);

#endif
