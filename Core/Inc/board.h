#ifndef BOARD_H
#define BOARD_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
  BOARD_LED_HEARTBEAT = 0,
  BOARD_LED_DROGUE,
  BOARD_LED_FAULT,
  BOARD_LED_MAIN
} board_led_t;

void board_safe_outputs_init(void);
void board_led_write(board_led_t led, bool on);
void board_led_toggle(board_led_t led);
void board_log(const char *fmt, ...);
uint32_t board_millis(void);

#endif
