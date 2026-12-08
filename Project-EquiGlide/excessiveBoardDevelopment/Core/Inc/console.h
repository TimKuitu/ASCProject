#ifndef CONSOLE_H
#define CONSOLE_H

/* SPEED 指令允许的转速上限（RPM），超过直接拒绝，避免误输入造成危险。 */
#ifndef CONSOLE_SPEED_MAX_RPM
#define CONSOLE_SPEED_MAX_RPM 150.0f
#endif

void Console_Init(void);
void Console_Poll(void);

#endif
