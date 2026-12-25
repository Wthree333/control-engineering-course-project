#include "controllers/serial_command.hpp"
#include "config/modes.hpp"
#include "drivers/uart.hpp"
#include "drivers/usb_serial.hpp"
#include "controllers/servo_test.hpp"
#include "controllers/pick_place.hpp"

#if SERVO_MODE == 9
#include <math.h>
#include <stdlib.h>
#include <string.h>

static constexpr uint8_t LINE_CAPACITY = 64;
static char line_buffer[LINE_CAPACITY];
static uint8_t line_length;
static bool line_overflow;
#endif

#if SERVO_MODE == 9 || SERVO_MODE == 10
static bool command_running;

void serial_command_init()
{
  serial_flush();
  command_running = false;
#if SERVO_MODE == 9
  line_length = 0;
  line_overflow = false;
#endif
#if SERVO_MODE == 10
  serial_status("READY A/B/C/G\r\n");
#else
  serial_status("READY\r\n");
#endif
}

#if SERVO_MODE == 9
static bool parse_coordinates(char *text, uint8_t count, float *values)
{
  char *cursor = text;
  for (uint8_t i = 0; i < count; ++i) {
    while (*cursor == ' ')
      ++cursor;
    char *end = nullptr;
    values[i] = strtof(cursor, &end);
    if (end == cursor || !isfinite(values[i]))
      return false;
    cursor = end;
  }
  while (*cursor == ' ')
    ++cursor;
  return *cursor == '\0';
}

static bool dispatch_line(char *line)
{
  float coordinates[3];

  if (strcmp(line, "CLEAR") == 0) {
    pick_place_clear();
    serial_status("CLEARED\r\n");
    return false;
  }

  if (strcmp(line, "RESET") == 0) {
    if (pick_place_holding()) {
      serial_status("ERROR HOLDING\r\n");
      return false;
    }
    if (!reset_start()) {
      serial_status("ERROR RESET\r\n");
      return false;
    }
    serial_status("START\r\n");
    return true;
  }

  if (strcmp(line, "G") == 0 || strcmp(line, "g") == 0) {
    if (pick_place_holding()) {
      serial_status("ERROR HOLDING\r\n");
      return false;
    }
    pick_place_start(PICK_A_X, PICK_A_Y, PICK_A_Z, PLACE_B_X, PLACE_B_Y, PLACE_B_Z);
    serial_status("START\r\n");
    return true;
  }

  if (strncmp(line, "PICK ", 5) == 0) {
    if (!parse_coordinates(line + 5, 3, coordinates) ||
        !pick_start(coordinates[0], coordinates[1], coordinates[2])) {
      serial_status("ERROR PICK\r\n");
      return false;
    }
    serial_status("START\r\n");
    return true;
  }

  if (strncmp(line, "PLACE ", 6) == 0) {
    if (!parse_coordinates(line + 6, 3, coordinates) ||
        !place_start(coordinates[0], coordinates[1], coordinates[2])) {
      serial_status("ERROR PLACE\r\n");
      return false;
    }
    serial_status("START\r\n");
    return true;
  }

  serial_status("ERROR COMMAND\r\n");
  return false;
}

static void receive_line_byte(uint8_t byte)
{
  if (byte == '\r' || byte == '\n') {
    if (line_overflow) {
      serial_status("ERROR LONG\r\n");
    } else if (line_length > 0) {
      line_buffer[line_length] = '\0';
      command_running = dispatch_line(line_buffer);
    }
    line_length = 0;
    line_overflow = false;
    return;
  }

  if (line_length + 1 < LINE_CAPACITY) {
    line_buffer[line_length++] = (char)byte;
  } else {
    line_overflow = true;
  }
}
#endif

void serial_command_task(void)
{
  if (usb_serial_take_connect_event())
    serial_status("READY\r\n");

  /* 每轮只读一个字节，运动期间也持续消费输入，避免重复命令排队。 */
  uint8_t command;
  if (serial_read(command) && !command_running) {
#if SERVO_MODE == 10
    JointId joint;
    switch (command) {
      case 'A':
      case 'a':
        joint = JOINT_A;
        break;
      case 'B':
      case 'b':
        joint = JOINT_B;
        break;
      case 'C':
      case 'c':
        joint = JOINT_C;
        break;
      case 'G':
      case 'g':
        joint = JOINT_G;
        break;
      default:
        return;
    }
    servo_selftest_start_axis(joint, AXIS_TEST_SPEED_DPS);
    char reply[] = "START A\r\n";
    reply[6] = command;
    serial_status(reply);
    command_running = true;
#else
    if ((command == 'G' || command == 'g') && line_length == 0) {
      char legacy_command[] = "g";
      command_running = dispatch_line(legacy_command);
    } else {
      receive_line_byte(command);
    }
#endif
  }

  if (!command_running)
    return;
#if SERVO_MODE == 10
  servo_selftest_task();
  if (!servo_selftest_done())
    return;
  serial_status("DONE\r\n");
#else
  pick_place_task();
  if (!pick_place_done())
    return;
  serial_status(pick_place_ok() ? "DONE\r\n" : "ABORT\r\n");
#endif
  serial_flush();
  command_running = false;
}
#endif
