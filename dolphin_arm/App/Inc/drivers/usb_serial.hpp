#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Non-blocking USB CDC transport used alongside USART10. */
bool usb_serial_read(uint8_t *value);
bool usb_serial_take_connect_event(void);
void usb_serial_flush(void);
void usb_serial_write(const uint8_t *data, uint16_t size);

#ifdef __cplusplus
}
#endif
