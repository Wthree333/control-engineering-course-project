#include "drivers/uart.hpp"
#include "drivers/usb_serial.hpp"
#include "config/board.hpp"
#include <string.h>

void serial_status(const char *message)
{
  const uint16_t length = (uint16_t)strlen(message);
  HAL_UART_Transmit(&huart10, (const uint8_t *)message, length, 10);
  usb_serial_write((const uint8_t *)message, length);
}

void serial_flush()
{
  __HAL_UART_SEND_REQ(&huart10, UART_RXDATA_FLUSH_REQUEST);
  usb_serial_flush();
}

bool serial_read(uint8_t &command)
{
  if (usb_serial_read(&command))
    return true;

  uint32_t flags = huart10.Instance->ISR;
  if (flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
    __HAL_UART_SEND_REQ(&huart10, UART_RXDATA_FLUSH_REQUEST);
    __HAL_UART_CLEAR_FLAG(&huart10,
                          UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
  } else if (flags & USART_ISR_RXNE_RXFNE) {
    command = (uint8_t)huart10.Instance->RDR;
    return true;
  }
  return false;
}
