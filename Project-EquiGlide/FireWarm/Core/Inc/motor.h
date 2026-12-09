#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* 双轮共用 TB6612：左轮 AIN1/AIN2 + PB8(TIM4_CH3)，右轮 BIN1/BIN2 + PB9(TIM4_CH4)。
   STBY 由 PB10 统一控制，任一轮有输出时拉高。 */

typedef enum
{
    MOTOR_LEFT = 0,
    MOTOR_RIGHT = 1,
    MOTOR_COUNT = 2
} MotorId;

/* 在 MX_GPIO_Init() 和 MX_TIM4_Init() 之后调用。 */
void Motor_Init(void);
/* 有符号占空比指令，单位为百分比，正数对应"前进"。 */
void Motor_SetSpeed(MotorId id, int16_t percent);
/* 关闭驱动输出（滑行），不是主动刹车。 */
void Motor_Stop(MotorId id);
void Motor_StopAll(void);
/* 返回最近一次下发的有符号占空比。 */
int16_t Motor_GetSpeed(MotorId id);
/* 读取对应通道当前比较寄存器，供锁定态释放条件核对。 */
uint32_t Motor_GetPwmCompare(MotorId id);

#endif
