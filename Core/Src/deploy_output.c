#include "deploy_output.h"

#include "app_config.h"
#include "board.h"
#include "main.h"
#include <string.h>

static void gpio_drogue_write(GPIO_PinState state)
{
#ifdef ENABLE_DEPLOY_GPIO
  HAL_GPIO_WritePin(DROGUE_CMD_GPIO_Port, DROGUE_CMD_Pin, state);
#else
  (void)state;
  HAL_GPIO_WritePin(DROGUE_CMD_GPIO_Port, DROGUE_CMD_Pin, GPIO_PIN_RESET);
#endif
}

static void gpio_main_write(GPIO_PinState state)
{
#ifdef ENABLE_DEPLOY_GPIO
  HAL_GPIO_WritePin(MAIN_CMD_GPIO_Port, MAIN_CMD_Pin, state);
#else
  (void)state;
  HAL_GPIO_WritePin(MAIN_CMD_GPIO_Port, MAIN_CMD_Pin, GPIO_PIN_RESET);
#endif
}

void deploy_output_init(deploy_output_t *out)
{
  memset(out, 0, sizeof(*out));
  gpio_drogue_write(GPIO_PIN_RESET);
  gpio_main_write(GPIO_PIN_RESET);
  board_led_write(BOARD_LED_DROGUE, false);
  board_led_write(BOARD_LED_MAIN, false);
  board_led_write(BOARD_LED_FAULT, false);
}

void deploy_output_set_armed(deploy_output_t *out, bool armed)
{
  out->armed = armed;
}

void deploy_output_fire_drogue(deploy_output_t *out, uint32_t now_ms)
{
  if (!out->armed || out->drogue_commanded) {
    return;
  }
  out->drogue_commanded = true;
  out->drogue_started_ms = now_ms;
  board_led_write(BOARD_LED_DROGUE, true);
  gpio_drogue_write(GPIO_PIN_SET);
}

void deploy_output_fire_main(deploy_output_t *out, uint32_t now_ms)
{
  if (!out->armed || out->main_commanded) {
    return;
  }
  out->main_commanded = true;
  out->main_started_ms = now_ms;
  board_led_write(BOARD_LED_MAIN, true);
  gpio_main_write(GPIO_PIN_SET);
}

void deploy_output_fault(deploy_output_t *out)
{
  out->armed = false;
  gpio_drogue_write(GPIO_PIN_RESET);
  gpio_main_write(GPIO_PIN_RESET);
  board_led_write(BOARD_LED_FAULT, true);
}

void deploy_output_update(deploy_output_t *out, uint32_t now_ms)
{
  if (out->drogue_commanded && ((now_ms - out->drogue_started_ms) >= APP_DEPLOY_PULSE_MS)) {
    gpio_drogue_write(GPIO_PIN_RESET);
  }
  if (out->main_commanded && ((now_ms - out->main_started_ms) >= APP_DEPLOY_PULSE_MS)) {
    gpio_main_write(GPIO_PIN_RESET);
  }
}
