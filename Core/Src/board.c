#include "board.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static GPIO_TypeDef *board_led_port(board_led_t led)
{
  (void)led;
  return LED_GPIO_Port;
}

static uint16_t board_led_pin(board_led_t led)
{
  switch (led) {
    case BOARD_LED_HEARTBEAT:
      return LED_HEARTBEAT_Pin;
    case BOARD_LED_DROGUE:
      return LED_DROGUE_Pin;
    case BOARD_LED_FAULT:
      return LED_FAULT_Pin;
    case BOARD_LED_MAIN:
      return LED_MAIN_Pin;
    default:
      return LED_FAULT_Pin;
  }
}

void board_safe_outputs_init(void)
{
  HAL_GPIO_WritePin(MPU9250_CS_GPIO_Port, MPU9250_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(ADXL375_CS_GPIO_Port, ADXL375_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(MS5611_CS_GPIO_Port, MS5611_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(DROGUE_CMD_GPIO_Port, DROGUE_CMD_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MAIN_CMD_GPIO_Port, MAIN_CMD_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_HEARTBEAT_Pin | LED_DROGUE_Pin | LED_FAULT_Pin | LED_MAIN_Pin, GPIO_PIN_RESET);
}

void board_led_write(board_led_t led, bool on)
{
  HAL_GPIO_WritePin(board_led_port(led), board_led_pin(led), on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void board_led_toggle(board_led_t led)
{
  HAL_GPIO_TogglePin(board_led_port(led), board_led_pin(led));
}

void board_log(const char *fmt, ...)
{
  char buffer[192];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
  va_end(args);

  if (len < 0) {
    return;
  }
  if ((size_t)len >= sizeof(buffer)) {
    len = (int)sizeof(buffer) - 1;
  }
  (void)HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)len, 50U);
}

uint32_t board_millis(void)
{
  return HAL_GetTick();
}
