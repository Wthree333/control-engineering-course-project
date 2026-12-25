#include "main.h"
#include <stdio.h>

/*
 * printf 重定向到 UART10（PE3=TX / PE2=RX，115200 8N1）。
 *
 * 为什么用 UART10 而不是 USART1：
 *   串口线接在板子的 UART10 排针上（24pin 扩展口旁边那个 4 针座），
 *   引脚 PE2/PE3。USART1（PA9/PA10）是另一路，没接线。
 *
 * 接线（TX/RX 交叉）：
 *   烧录器 TX  →  板子 UART10 的 RX  (PE2)
 *   烧录器 RX  →  板子 UART10 的 TX  (PE3)
 *   烧录器 GND →  板子 GND
 *
 * 工程里 Core/Src/syscalls.c 只声明了 __io_putchar 的弱符号，
 * 这里提供强定义：_write -> __io_putchar -> HAL_UART_Transmit。
 *
 * 注意：本工程链接 --specs=nano.specs，printf 默认不支持浮点。
 * 打 %f 会输出空白，所以调用方要用整数（放大 100 倍）输出。
 */

#include "config/board.hpp"

extern "C" int __io_putchar(int ch)
{
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&huart10, &c, 1, 10);
  return ch;
}
