#include "main.h"

#include "adxl375.h"
#include "app_config.h"
#include "board.h"
#include "deploy_output.h"
#include "flight_state.h"
#include "kalman1d.h"
#include "mpu9250.h"
#include "ms5611.h"
#include "spi_bus.h"
#include <math.h>

SPI_HandleTypeDef hspi2;
UART_HandleTypeDef huart2;
TIM_HandleTypeDef htim2;

/* ============================================================
 * DEBUG WATCH VARIABLES
 * STM32CubeIDE Expressions ekranında bunları izle.
 * ============================================================ */

volatile float Temperature = 0.0f;
volatile float Humidity = 0.0f;
volatile float Pressure = 0.0f;

volatile float altitude_m = 0.0f;
volatile float velocity_mps = 0.0f;
volatile float acceleration_mps2 = 0.0f;

volatile float mpu_accel_g[3] = {0.0f, 0.0f, 0.0f};
volatile float mpu_gyro_dps[3] = {0.0f, 0.0f, 0.0f};

volatile float adxl_accel_g[3] = {0.0f, 0.0f, 0.0f};

volatile uint8_t mpu_ok_debug = 0;
volatile uint8_t adxl_ok_debug = 0;
volatile uint8_t baro_ok_debug = 0;
volatile uint8_t sensors_ok_debug = 0;

volatile uint32_t debug_time_ms = 0;
volatile uint32_t SUM = 0;

/* GPS şu an bu kodda yok.
 * Expressions hata vermesin diye ekliyorum.
 */
volatile float latitude = 0.0f;
volatile float longitude = 0.0f;
volatile float speed = 0.0f;
volatile uint8_t satellite_count = 0;
volatile uint8_t fix_valid = 0;
volatile uint32_t utc_time = 0;

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static HAL_StatusTypeDef SystemClock_Config_HSE(void);
static HAL_StatusTypeDef SystemClock_Config_HSI(void);
static float calibrate_axis_bias_mpu(const spi_device_t *dev, mpu9250_sample_t *sample);
static float calibrate_axis_bias_adxl(const spi_device_t *dev, adxl375_sample_t *sample);
static float select_vertical_accel_mps2(const mpu9250_sample_t *mpu, const adxl375_sample_t *adxl, float mpu_bias_g, float adxl_bias_g);

int main(void)
{
  HAL_Init();
  MX_GPIO_Init();
  SystemClock_Config();
  MX_SPI2_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();

  board_safe_outputs_init();
  spi_bus_init();
  (void)HAL_TIM_Base_Start_IT(&htim2);

  spi_device_t mpu_dev = {
    .hspi = &hspi2,
    .cs_port = MPU9250_CS_GPIO_Port,
    .cs_pin = MPU9250_CS_Pin,
    .name = "MPU9250"
  };

  spi_device_t adxl_dev = {
    .hspi = &hspi2,
    .cs_port = ADXL375_CS_GPIO_Port,
    .cs_pin = ADXL375_CS_Pin,
    .name = "ADXL375"
  };

  spi_device_t ms_dev = {
    .hspi = &hspi2,
    .cs_port = MS5611_CS_GPIO_Port,
    .cs_pin = MS5611_CS_Pin,
    .name = "MS5611"
  };

  mpu9250_sample_t mpu = { 0 };
  adxl375_sample_t adxl = { 0 };
  ms5611_t baro = { 0 };
  deploy_output_t deploy = { 0 };
  flight_state_t fsm = { 0 };
  kalman1d_t kf = { 0 };

  deploy_output_init(&deploy);
  flight_state_init(&fsm, board_millis());

  board_log("\r\nRocketFC_F407_A2 boot\r\n");
  board_log("Build: safe deploy GPIO default=%s\r\n",
#ifdef ENABLE_DEPLOY_GPIO
            "enabled"
#else
            "disabled"
#endif
  );

  bool mpu_ok = mpu9250_init(&mpu_dev, &mpu);
  bool adxl_ok = adxl375_init(&adxl_dev, &adxl);
  bool baro_ok = ms5611_init(&ms_dev, &baro);

  board_log("MPU9250: %s WHO=0x%02X\r\n", mpu_ok ? "OK" : "FAIL", mpu.who_am_i);
  board_log("ADXL375: %s ID=0x%02X\r\n", adxl_ok ? "OK" : "FAIL", adxl.device_id);
  board_log("MS5611:  %s P=%.1fPa T=%.2fC\r\n", baro_ok ? "OK" : "FAIL", baro.pressure_pa, baro.temperature_c);

  if (baro_ok) {
    baro_ok = ms5611_calibrate_reference(&ms_dev, &baro, 32U);
    board_log("Pad pressure reference: %.1fPa %s\r\n", baro.reference_pressure_pa, baro_ok ? "OK" : "FAIL");
  }

  const float mpu_bias_g = mpu_ok ? calibrate_axis_bias_mpu(&mpu_dev, &mpu) : 0.0f;
  const float adxl_bias_g = adxl_ok ? calibrate_axis_bias_adxl(&adxl_dev, &adxl) : 0.0f;

  board_log("Vertical bias: MPU=%.4fg ADXL=%.4fg\r\n", mpu_bias_g, adxl_bias_g);

  kalman1d_init(&kf, 0.0f, 0.0f, 0.0f);

  uint32_t last_loop_ms = board_millis();
  uint32_t last_log_ms = last_loop_ms;
  uint32_t last_heartbeat_ms = last_loop_ms;

  while (1) {
    const uint32_t now_ms = board_millis();

    deploy_output_update(&deploy, now_ms);

    if ((now_ms - last_heartbeat_ms) >= APP_HEARTBEAT_PERIOD_MS) {
      last_heartbeat_ms = now_ms;
      board_led_toggle(BOARD_LED_HEARTBEAT);
    }

    if ((now_ms - last_loop_ms) < APP_LOOP_PERIOD_MS) {
      continue;
    }

    const float dt_s = (float)(now_ms - last_loop_ms) * 0.001f;
    last_loop_ms = now_ms;

    mpu_ok = mpu9250_read(&mpu_dev, &mpu);
    adxl_ok = adxl375_read(&adxl_dev, &adxl);
    baro_ok = ms5611_read(&ms_dev, &baro);

    const bool sensors_ok = mpu_ok && adxl_ok && baro_ok;

    /* ============================================================
     * DEBUG WATCH UPDATE
     * Bu değişkenler STM32CubeIDE Expressions ekranında görünür.
     * ============================================================ */

    debug_time_ms = now_ms;

    mpu_ok_debug = mpu_ok ? 1U : 0U;
    adxl_ok_debug = adxl_ok ? 1U : 0U;
    baro_ok_debug = baro_ok ? 1U : 0U;
    sensors_ok_debug = sensors_ok ? 1U : 0U;

    Temperature = baro.temperature_c;
    Pressure = baro.pressure_pa;
    Humidity = 0.0f;

    mpu_accel_g[0] = mpu.accel_g[0];
    mpu_accel_g[1] = mpu.accel_g[1];
    mpu_accel_g[2] = mpu.accel_g[2];

    mpu_gyro_dps[0] = mpu.gyro_dps[0];
    mpu_gyro_dps[1] = mpu.gyro_dps[1];
    mpu_gyro_dps[2] = mpu.gyro_dps[2];

    adxl_accel_g[0] = adxl.accel_g[0];
    adxl_accel_g[1] = adxl.accel_g[1];
    adxl_accel_g[2] = adxl.accel_g[2];

    SUM++;

    const float accel_mps2 = select_vertical_accel_mps2(&mpu, &adxl, mpu_bias_g, adxl_bias_g);

    kalman1d_predict(&kf, dt_s);

    if (baro_ok) {
      kalman1d_update_altitude(&kf, baro.altitude_m);
    }

    if (mpu_ok || adxl_ok) {
      kalman1d_update_acceleration(&kf, accel_mps2);
    }

    flight_state_input_t fsm_in = {
      .time_ms = now_ms,
      .altitude_m = kalman1d_altitude(&kf),
      .velocity_mps = kalman1d_velocity(&kf),
      .acceleration_mps2 = kalman1d_acceleration(&kf),
      .sensors_ok = sensors_ok
    };

    altitude_m = fsm_in.altitude_m;
    velocity_mps = fsm_in.velocity_mps;
    acceleration_mps2 = fsm_in.acceleration_mps2;

    flight_state_output_t fsm_out = flight_state_update(&fsm, &fsm_in);

    deploy_output_set_armed(&deploy, fsm_out.deployment_allowed);

    if (fsm_out.fault_event) {
      deploy_output_fault(&deploy);
    }

    if (fsm_out.drogue_event) {
      board_log("EVENT,DROGUE,%.2f,%.2f\r\n", fsm_in.altitude_m, fsm_in.velocity_mps);
      deploy_output_fire_drogue(&deploy, now_ms);
    }

    if (fsm_out.main_event) {
      board_log("EVENT,MAIN,%.2f,%.2f\r\n", fsm_in.altitude_m, fsm_in.velocity_mps);
      deploy_output_fire_main(&deploy, now_ms);
    }

    if ((now_ms - last_log_ms) >= APP_LOG_PERIOD_MS) {
      last_log_ms = now_ms;

      board_log("T,%lu,%s,ALT,%.2f,VEL,%.2f,ACC,%.2f,P,%.1f,TEMP,%.2f,OK,%u%u%u\r\n",
                (unsigned long)now_ms,
                flight_state_name(fsm_out.state),
                fsm_in.altitude_m,
                fsm_in.velocity_mps,
                fsm_in.acceleration_mps2,
                baro.pressure_pa,
                baro.temperature_c,
                mpu_ok ? 1U : 0U,
                adxl_ok ? 1U : 0U,
                baro_ok ? 1U : 0U);
    }
  }
}

static float calibrate_axis_bias_mpu(const spi_device_t *dev, mpu9250_sample_t *sample)
{
  float sum = 0.0f;
  uint16_t valid = 0U;

  for (uint16_t i = 0U; i < 128U; i++) {
    if (mpu9250_read(dev, sample)) {
      sum += sample->accel_g[APP_VERTICAL_AXIS_INDEX];
      valid++;
    }
    HAL_Delay(5U);
  }

  return (valid > 0U) ? (sum / (float)valid) : 0.0f;
}

static float calibrate_axis_bias_adxl(const spi_device_t *dev, adxl375_sample_t *sample)
{
  float sum = 0.0f;
  uint16_t valid = 0U;

  for (uint16_t i = 0U; i < 128U; i++) {
    if (adxl375_read(dev, sample)) {
      sum += sample->accel_g[APP_VERTICAL_AXIS_INDEX];
      valid++;
    }
    HAL_Delay(5U);
  }

  return (valid > 0U) ? (sum / (float)valid) : 0.0f;
}

static float select_vertical_accel_mps2(const mpu9250_sample_t *mpu, const adxl375_sample_t *adxl, float mpu_bias_g, float adxl_bias_g)
{
  const float mpu_linear_g = mpu->accel_g[APP_VERTICAL_AXIS_INDEX] - mpu_bias_g;
  const float adxl_linear_g = adxl->accel_g[APP_VERTICAL_AXIS_INDEX] - adxl_bias_g;

  float selected_g = 0.0f;

  if (mpu->healthy && adxl->healthy) {
    selected_g = (fabsf(adxl_linear_g) > 12.0f) ? adxl_linear_g : mpu_linear_g;
  } else if (adxl->healthy) {
    selected_g = adxl_linear_g;
  } else if (mpu->healthy) {
    selected_g = mpu_linear_g;
  }

  return selected_g * APP_GRAVITY_MPS2;
}

static void SystemClock_Config(void)
{
  if (SystemClock_Config_HSE() == HAL_OK) {
    return;
  }

  board_led_write(BOARD_LED_FAULT, true);

  if (SystemClock_Config_HSI() != HAL_OK) {
    Error_Handler();
  }
}

static HAL_StatusTypeDef SystemClock_Config_HSE(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
  RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8U;
  RCC_OscInitStruct.PLL.PLLN = 336U;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7U;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    return HAL_ERROR;
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 |
                                RCC_CLOCKTYPE_PCLK2;

  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
    return HAL_ERROR;
  }

  if (HAL_GetREVID() >= 0x1001U) {
    __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
  }

  return HAL_OK;
}

static HAL_StatusTypeDef SystemClock_Config_HSI(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
  RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

  (void)HAL_RCC_DeInit();

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16U;
  RCC_OscInitStruct.PLL.PLLN = 336U;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7U;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    return HAL_ERROR;
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK |
                                RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 |
                                RCC_CLOCKTYPE_PCLK2;

  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
    return HAL_ERROR;
  }

  if (HAL_GetREVID() >= 0x1001U) {
    __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
  }

  return HAL_OK;
}

static void MX_SPI2_Init(void)
{
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10U;

  if (HAL_SPI_Init(&hspi2) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200U;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;

  if (HAL_UART_Init(&huart2) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = { 0 };
  TIM_MasterConfigTypeDef sMasterConfig = { 0 };

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 8400U - 1U;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 10U - 1U;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
    Error_Handler();
  }

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;

  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
    Error_Handler();
  }

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = { 0 };

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  board_safe_outputs_init();

  GPIO_InitStruct.Pin = MPU9250_CS_Pin | ADXL375_CS_Pin | MS5611_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = DROGUE_CMD_Pin | MAIN_CMD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LED_HEARTBEAT_Pin |
                        LED_DROGUE_Pin |
                        LED_FAULT_Pin |
                        LED_MAIN_Pin;

  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = MPU9250_INT_Pin | ADXL375_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  board_safe_outputs_init();
}

void Error_Handler(void)
{
  __disable_irq();

  HAL_GPIO_WritePin(DROGUE_CMD_GPIO_Port, DROGUE_CMD_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MAIN_CMD_GPIO_Port, MAIN_CMD_Pin, GPIO_PIN_RESET);

  board_led_write(BOARD_LED_FAULT, true);

  while (1) {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
  Error_Handler();
}
#endif
