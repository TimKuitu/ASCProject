/* =====================================================================
 *  FireWarm · 串口通讯自测
 * ---------------------------------------------------------------------
 *  硬件（见 docs/FireWarm_引脚核对.md）：
 *    USART1  PA9 TX / PA10 RX  ←→  CH340N  ←→  PC 终端（115200 8N1）
 *    USART2  PA2 TX / PA3  RX  ←→  蓝牙模块（9600 8N1）
 *
 *  自测内容：
 *    1. 上电横幅 + sysclk / 波特率 / 中断状态摘要。
 *    2. USART1 每 1 s 输出一行心跳，底板指示灯 PD2 同步翻转。
 *    3. 两路串口都收：字符即时回显，回车后整行交给命令解析。
 *    4. 命令：help / info / ping / echo on|off / stats / clear。
 *    未知文本原样回显并倒序输出，肉眼即可判断有没有错位串码。
 *
 *  设计要点：
 *    - 不用 HAL_UART_Receive_IT：它和 HAL_UART_Transmit 共用 huart 的 __HAL_LOCK，
 *      主循环发心跳时若恰逢收字节，ISR 里重新武装会拿到 BUSY，接收就此停摆。
 *      这里直接读写寄存器：发送轮询 TXE，接收走 RXNE 中断，不碰 HAL 锁。
 *    - 不占 DMA：DMA2 Stream0/Ch0 已分给 ADC1。
 *    - ISR 只往接收环形缓冲塞字节；拼行、回显、解析全在主循环。
 *      这样连发两行命令不会粘成一行，中断里也不会做耗时操作。
 * ===================================================================== */
#include "uart_test.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>
#include <stdarg.h>

/* ------------------------------------------------------------------ */
/* 参数                                                               */
/* ------------------------------------------------------------------ */
#define LINE_MAX        96u   /* 单行最大长度（含 '\0'） */
#define OUT_MAX         144u  /* 单条输出缓冲 */
#define RX_RING_SIZE    128u  /* 接收环形缓冲，必须是 2 的幂 */
#define ECHO_RING_SIZE  32u   /* 回显环形缓冲，必须是 2 的幂 */
#define TX_TIMEOUT_MS   50u   /* 单字节发送超时，卡住就丢弃 */
#define HEARTBEAT_MS    1000u /* 心跳周期 */

/* 索引用掩码取模。单写者 / 单读者结构，跨 ISR 与主循环无需关中断。 */
#define RX_MASK         (RX_RING_SIZE - 1u)
#define ECHO_MASK       (ECHO_RING_SIZE - 1u)

typedef struct {
    UART_HandleTypeDef *huart;
    const char         *name;

    /* ISR 生产、主循环消费 */
    volatile uint8_t    rx_ring[RX_RING_SIZE];
    volatile uint16_t   rx_head;
    volatile uint16_t   rx_tail;

    /* 拼行状态，只有主循环读写 */
    char                line[LINE_MAX];
    uint16_t            len;
    uint8_t             overflow;

    /* 回显队列：ISR 入队，主循环出队 */
    volatile char       echo_ring[ECHO_RING_SIZE];
    volatile uint16_t   echo_head;
    volatile uint16_t   echo_tail;

    volatile uint32_t   rx_bytes;
    volatile uint32_t   rx_errors;
    volatile uint32_t   rx_dropped;
    volatile uint32_t   tx_bytes;
} UartChannel_t;

/* ------------------------------------------------------------------ */
/* 状态                                                               */
/* ------------------------------------------------------------------ */
static UartChannel_t ch_console = { .huart = &huart1, .name = "USART1" };  /* CH340 */
static UartChannel_t ch_bt      = { .huart = &huart2, .name = "USART2" };  /* 蓝牙 */

static volatile uint8_t echo_enabled = 1u;
static uint32_t uptime_s     = 0;
static uint32_t hb_count     = 0;
static uint8_t  led_level    = 0;
static uint32_t last_hb_tick = 0;

/* ------------------------------------------------------------------ */
/* 寄存器级发送                                                       */
/* ------------------------------------------------------------------ */
static void tx_byte(UartChannel_t *c, char ch)
{
    uint32_t start = HAL_GetTick();

    while ((c->huart->Instance->SR & USART_SR_TXE) == 0u) {
        if ((HAL_GetTick() - start) > TX_TIMEOUT_MS) {
            return;                    /* 超时丢弃，绝不在这里死等 */
        }
    }
    c->huart->Instance->DR = (uint16_t)(uint8_t)ch;
    c->tx_bytes++;
}

static void tx_buf(UartChannel_t *c, const char *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        tx_byte(c, buf[i]);
    }
}

/* 统一格式化输出；行尾自动补 \r\n，串口助手和 Linux 终端都正常换行。 */
static void uart_printf(UartChannel_t *c, const char *fmt, ...)
{
    char buf[OUT_MAX];
    va_list ap;
    int n;

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n < 0) {
        return;
    }
    if ((size_t)n > sizeof(buf) - 3u) {
        n = (int)(sizeof(buf) - 3u);   /* 超长截断，保留 \r\n */
    }
    buf[n++] = '\r';
    buf[n++] = '\n';
    tx_buf(c, buf, (uint16_t)n);
}

/* ------------------------------------------------------------------ */
/* 回显队列                                                           */
/* ------------------------------------------------------------------ */
static void echo_push(UartChannel_t *c, char ch)
{
    uint16_t next = (uint16_t)((c->echo_head + 1u) & ECHO_MASK);
    if (next == c->echo_tail) {
        return;                        /* 满了就丢回显，不影响收数据 */
    }
    c->echo_ring[c->echo_head] = ch;
    c->echo_head = next;
}

/* 丢掉尚未发出的回显字节，避免关掉再打开时冒出旧字符。 */
static void echo_reset(UartChannel_t *c)
{
    c->echo_tail = c->echo_head;
}

static void echo_flush(UartChannel_t *c)
{
    while (c->echo_tail != c->echo_head) {
        char ch = c->echo_ring[c->echo_tail];
        c->echo_tail = (uint16_t)((c->echo_tail + 1u) & ECHO_MASK);
        if (ch == '\r') {
            tx_byte(c, '\r');          /* 终端回车补换行，否则提示符冲掉当前行 */
            tx_byte(c, '\n');
        } else {
            tx_byte(c, ch);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 接收中断：只入队，不做任何业务                                     */
/* ------------------------------------------------------------------ */
static UartChannel_t *channel_of(USART_TypeDef *inst)
{
    if (inst == USART1) {
        return &ch_console;
    }
    if (inst == USART2) {
        return &ch_bt;
    }
    return 0;
}

/* 由 stm32f4xx_it.c 的 USARTx_IRQHandler 调用。 */
void UartTest_IRQHandler(UART_HandleTypeDef *huart)
{
    USART_TypeDef *inst = huart->Instance;
    UartChannel_t *c = channel_of(inst);
    uint32_t sr;

    if (c == 0) {
        return;
    }

    sr = inst->SR;

    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE |
               USART_SR_NE | USART_SR_PE)) != 0u) {
        /* 先读 SR 再读 DR，才能把 ORE/FE/NE/PE 一起清掉。 */
        char ch = (char)(inst->DR & 0xFFu);

        if ((sr & (USART_SR_ORE | USART_SR_FE |
                   USART_SR_NE | USART_SR_PE)) != 0u) {
            c->rx_errors++;            /* 坏字节不入队 */
        } else {
            uint16_t next = (uint16_t)((c->rx_head + 1u) & RX_MASK);

            c->rx_bytes++;
            if (next == c->rx_tail) {
                c->rx_dropped++;       /* 主循环没跟上，丢最新字节保住旧数据 */
            } else {
                c->rx_ring[c->rx_head] = (uint8_t)ch;
                c->rx_head = next;
            }
        }
    }

    if ((sr & USART_SR_IDLE) != 0u) {
        (void)inst->DR;                /* 读 SR+DR 清 IDLE */
    }
}

/* 打开 RXNE 与错误中断。HAL_UART_Init 已完成引脚 / 时钟 / 波特率。 */
static void rx_interrupt_enable(UartChannel_t *c)
{
    c->huart->Instance->CR1 |= (USART_CR1_RXNEIE | USART_CR1_PEIE);
    c->huart->Instance->CR3 |= USART_CR3_EIE;
}

/* ------------------------------------------------------------------ */
/* 命令处理                                                           */
/* ------------------------------------------------------------------ */
static void print_help(UartChannel_t *c)
{
    uart_printf(c, "commands:");
    uart_printf(c, "  help          - this list");
    uart_printf(c, "  info          - clock / baud / rx state");
    uart_printf(c, "  ping          - reply pong");
    uart_printf(c, "  echo on|off   - local echo (now: %s)", echo_enabled ? "on" : "off");
    uart_printf(c, "  stats         - byte counters");
    uart_printf(c, "  clear         - reset counters");
    uart_printf(c, "  <text>        - echoed as [reply]/[reverse]");
}

static void print_info(UartChannel_t *c, UartChannel_t *self)
{
    uart_printf(c, "--- FireWarm uart self-test ---");
    uart_printf(c, "mcu      : STM32F401RET6 (LQFP64)");
    uart_printf(c, "sysclk   : %lu Hz (HSI)",
                (unsigned long)HAL_RCC_GetSysClockFreq());
    uart_printf(c, "pclk1/2  : %lu / %lu Hz",
                (unsigned long)HAL_RCC_GetPCLK1Freq(),
                (unsigned long)HAL_RCC_GetPCLK2Freq());
    uart_printf(c, "USART1   : PA9/PA10 CH340, %lu baud 8N1",
                (unsigned long)huart1.Init.BaudRate);
    uart_printf(c, "USART2   : PA2/PA3 BT, %lu baud 8N1",
                (unsigned long)huart2.Init.BaudRate);
    uart_printf(c, "this side: %s, echo %s, line max %u",
                self->name, echo_enabled ? "on" : "off", (unsigned)LINE_MAX);
    uart_printf(c, "rx state : %s, dropped %lu",
                (huart1.Instance->CR1 & USART_CR1_RXNEIE) ? "interrupt armed" : "disabled",
                (unsigned long)ch_console.rx_dropped);
}

/* 原地按空格拆 argv；line 会被写坏，调用方需自备原文。 */
static int split_args(char *line, char *argv[], int max_argc)
{
    int argc = 0;
    char *p = line;

    while (*p != '\0' && argc < max_argc) {
        while (*p == ' ' || *p == '\t') {
            *p++ = '\0';
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') {
            p++;
        }
    }
    return argc;
}

static void handle_line(UartChannel_t *c, char *line)
{
    char raw[LINE_MAX];
    char *argv[4];
    int argc;

    strncpy(raw, line, sizeof(raw) - 1u);
    raw[sizeof(raw) - 1u] = '\0';

    argc = split_args(line, argv, 4);
    if (argc == 0) {
        return;
    }

    const char *cmd = argv[0];

    if (strcmp(cmd, "help") == 0 || strcmp(cmd, "?") == 0) {
        print_help(c);
        return;
    }
    if (strcmp(cmd, "info") == 0) {
        print_info(c, c);
        return;
    }
    if (strcmp(cmd, "ping") == 0) {
        uart_printf(c, "pong (tick=%lu)", (unsigned long)HAL_GetTick());
        return;
    }
    if (strcmp(cmd, "echo") == 0) {
        if (argc >= 2 && strcmp(argv[1], "on") == 0) {
            echo_enabled = 1u;
            uart_printf(c, "echo on");
        } else if (argc >= 2 && strcmp(argv[1], "off") == 0) {
            echo_enabled = 0u;
            echo_reset(&ch_console);
            echo_reset(&ch_bt);
            uart_printf(c, "echo off");
        } else {
            uart_printf(c, "usage: echo on|off");
        }
        return;
    }
    if (strcmp(cmd, "stats") == 0) {
        uart_printf(c, "USART1 rx=%lu tx=%lu err=%lu drop=%lu",
                    (unsigned long)ch_console.rx_bytes,
                    (unsigned long)ch_console.tx_bytes,
                    (unsigned long)ch_console.rx_errors,
                    (unsigned long)ch_console.rx_dropped);
        uart_printf(c, "USART2 rx=%lu tx=%lu err=%lu drop=%lu",
                    (unsigned long)ch_bt.rx_bytes,
                    (unsigned long)ch_bt.tx_bytes,
                    (unsigned long)ch_bt.rx_errors,
                    (unsigned long)ch_bt.rx_dropped);
        uart_printf(c, "hb=%lu uptime=%lu s",
                    (unsigned long)hb_count, (unsigned long)uptime_s);
        return;
    }
    if (strcmp(cmd, "clear") == 0) {
        ch_console.rx_bytes = ch_console.tx_bytes = ch_console.rx_errors = 0u;
        ch_console.rx_dropped = 0u;
        ch_bt.rx_bytes = ch_bt.tx_bytes = ch_bt.rx_errors = 0u;
        ch_bt.rx_dropped = 0u;
        hb_count = 0u;
        uart_printf(c, "counters cleared");
        return;
    }

    /* 未知命令：同时验证 RX 与 TX，再倒序输出，肉眼看有没有错位串码。 */
    uart_printf(c, "[reply] %s", raw);

    char rev[LINE_MAX];
    size_t n = strlen(raw);
    if (n >= sizeof(rev)) {
        n = sizeof(rev) - 1u;
    }
    for (size_t i = 0; i < n; i++) {
        rev[i] = raw[n - 1u - i];
    }
    rev[n] = '\0';
    uart_printf(c, "[reverse] %s", rev);
}

/* ------------------------------------------------------------------ */
/* 主循环拼行                                                         */
/* ------------------------------------------------------------------ */
static void feed(UartChannel_t *c, char ch)
{
    if (ch == '\r' || ch == '\n') {
        if (c->len > 0u) {
            char copy[LINE_MAX];

            c->line[c->len] = '\0';
            memcpy(copy, c->line, (size_t)c->len + 1u);
            c->len = 0u;

            if (echo_enabled) {
                echo_push(c, '\r');
            }
            if (c->overflow) {
                c->overflow = 0u;
                uart_printf(c, "line too long, truncated");
            }
            /* 逐行解析，连发多行各自独立 */
            handle_line(c, copy);
        } else if (ch == '\r' && echo_enabled) {
            echo_push(c, '\r');        /* 空行回车也回显，确认链路通 */
        }
    } else if (ch == 0x7Fu || ch == 0x08u) {
        if (c->len > 0u) {
            c->len--;
            if (echo_enabled) {
                echo_push(c, 0x08);    /* 退格：\b 空格 \b */
                echo_push(c, ' ');
                echo_push(c, 0x08);
            }
        }
    } else if (ch >= 0x20 && ch < 0x7F) {
        if (c->len < LINE_MAX - 1u) {
            c->line[c->len++] = ch;
            if (echo_enabled) {
                echo_push(c, ch);
            }
        } else {
            c->overflow = 1u;
        }
    }
    /* 其它控制字符直接忽略 */
}

/* 主循环侧：把环形缓冲里的字节全部取出拼行，再把回显发出去。 */
static void service_rx(UartChannel_t *c)
{
    while (c->rx_tail != c->rx_head) {
        char ch = (char)c->rx_ring[c->rx_tail];
        c->rx_tail = (uint16_t)((c->rx_tail + 1u) & RX_MASK);
        feed(c, ch);
    }

    if (echo_enabled) {
        echo_flush(c);
    }
}

/* ------------------------------------------------------------------ */
/* 对外接口                                                           */
/* ------------------------------------------------------------------ */
void UartTest_Init(void)
{
    rx_interrupt_enable(&ch_console);
    rx_interrupt_enable(&ch_bt);

    uart_printf(&ch_console, "");
    uart_printf(&ch_console, "========================================");
    uart_printf(&ch_console, " FireWarm uart self-test (USART1 115200)");
    uart_printf(&ch_console, " build %s %s", __DATE__, __TIME__);
    uart_printf(&ch_console, "========================================");

    uart_printf(&ch_bt, "FireWarm BT link ready @ %lu 8N1",
                (unsigned long)huart2.Init.BaudRate);

    last_hb_tick = HAL_GetTick();

    print_info(&ch_console, &ch_console);
    print_help(&ch_console);
    uart_printf(&ch_console, "type 'ping' + Enter to verify RX");
}

void UartTest_Poll(void)
{
    service_rx(&ch_console);
    service_rx(&ch_bt);

    uint32_t now = HAL_GetTick();
    if ((now - last_hb_tick) >= HEARTBEAT_MS) {
        last_hb_tick += HEARTBEAT_MS;   /* 累加，长期运行不漂移 */
        uptime_s++;
        hb_count++;

        led_level ^= 1u;
        HAL_GPIO_WritePin(LED_TIP_GPIO_Port, LED_TIP_Pin,
                          led_level ? GPIO_PIN_SET : GPIO_PIN_RESET);

        uart_printf(&ch_console, "[hb %lu] up=%lus tick=%lu rx=%lu/%lu",
                    (unsigned long)hb_count,
                    (unsigned long)uptime_s,
                    (unsigned long)now,
                    (unsigned long)ch_console.rx_bytes,
                    (unsigned long)ch_bt.rx_bytes);
    }
}