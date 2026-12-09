#ifndef COMMAND_LINE_H
#define COMMAND_LINE_H

#include <stdbool.h>
#include <stdint.h>

/* ASCII 行累加器：只接受可打印字节，上限 COMMAND_LINE_SIZE-1，
   遇 CR/LF 结束，越界或出现不可打印字节整行丢弃。 */

#define COMMAND_LINE_SIZE 48U
#define COMMAND_LINE_MAX (COMMAND_LINE_SIZE - 1U)

void CommandLine_Reset(void);
/* 返回 true 表示一行已完成，文本用 CommandLine_Text() 读取。 */
bool CommandLine_Feed(uint8_t byte);
const char *CommandLine_Text(void);

#endif