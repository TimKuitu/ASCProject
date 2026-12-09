#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

#include <stdbool.h>

/* MG310 Hall 编码器，1:20 减速箱，四倍频后 1064.1 counts / 输出轴圈。
   换电机后先用串口 enc 命令手转一圈核对，再改这个常数。 */
#define ENCODER_CPR 1064.1f

typedef enum
{
    ENCODER_LEFT = 0,
    ENCODER_RIGHT = 1,
    ENCODER_COUNT = 2
} EncoderId;

/* 正转方向符号：左轮 TIM2 计数随正转减小，右轮 TIM3 随正转增大。
   实车若某轮反馈符号相反，只改这里，不要改控制算法。 */
#define ENCODER_L_SIGN (-1)
#define ENCODER_R_SIGN (+1)

_Static_assert(ENCODER_L_SIGN == 1 || ENCODER_L_SIGN == -1, "ENCODER_L_SIGN must be +/-1");
_Static_assert(ENCODER_R_SIGN == 1 || ENCODER_R_SIGN == -1, "ENCODER_R_SIGN must be +/-1");

HAL_StatusTypeDef Encoder_Init(void);
/* 累计计数（已乘方向符号），32 位定时器回绕与 16 位定时器都安全。 */
int64_t Encoder_GetCount(EncoderId id);
/* 由实际采样间隔换算有符号输出轴转速，单位 rpm。 */
float Encoder_CalculateRPM(int64_t delta_count, uint32_t elapsed_ms);
/* 读取并清除自上次调用以来是否出现过非法跳变。 */
bool Encoder_TakeInvalidTransition(EncoderId id);

#endif
