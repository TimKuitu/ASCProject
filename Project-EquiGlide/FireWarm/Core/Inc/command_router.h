#ifndef COMMAND_ROUTER_H
#define COMMAND_ROUTER_H

#include <stdbool.h>
#include <stdint.h>

/* 单一路由：同一字节流既可能是 ASCII 行命令，也可能是 ver=2 二进制帧。
   本模块是唯一入口，保证二进制载荷永远不会进入 ASCII 解析器。 */

void CommandRouter_Init(void);
/* 喂入一个字节。返回 true 表示此刻完成并执行了一条 ASCII 命令。 */
bool CommandRouter_Feed(uint8_t);
void CommandRouter_ResetLine(void);
uint32_t CommandRouter_AsciiCommands(void);
uint32_t CommandRouter_AsciiBlocked(void);

#endif