#pragma once
#include <stdint.h>
void serial_status(const char *message);
void serial_flush();
bool serial_read(uint8_t &command);
