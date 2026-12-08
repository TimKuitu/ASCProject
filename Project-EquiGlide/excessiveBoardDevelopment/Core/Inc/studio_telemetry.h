#ifndef STUDIO_TELEMETRY_H
#define STUDIO_TELEMETRY_H

#include <stdint.h>

#ifndef STUDIO_TELEMETRY_HZ
#define STUDIO_TELEMETRY_HZ 25U
#endif

void StudioTelemetry_Init(void);
void StudioTelemetry_Poll(int64_t encoder_count);

#endif
