#ifndef STUDIO_TELEMETRY_H
#define STUDIO_TELEMETRY_H

#include <stdint.h>

/* SmartCar Studio v1 遥测帧（MCU→PC，ver=1）。
   type 2 PID / type 3 电机 / type 4 系统，与 v2 调参协议共用 USART1。 */

#ifndef STUDIO_TELEMETRY_HZ
#define STUDIO_TELEMETRY_HZ 25U
#endif

void StudioTelemetry_Init(void);
void StudioTelemetry_Poll(void);

#endif