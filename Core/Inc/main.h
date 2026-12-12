#ifndef MAIN_H
#define MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

#define MPU9250_CS_Pin      GPIO_PIN_12
#define MPU9250_CS_GPIO_Port GPIOB
#define ADXL375_CS_Pin      GPIO_PIN_0
#define ADXL375_CS_GPIO_Port GPIOB
#define MS5611_CS_Pin       GPIO_PIN_1
#define MS5611_CS_GPIO_Port GPIOB

#define DROGUE_CMD_Pin      GPIO_PIN_9
#define DROGUE_CMD_GPIO_Port GPIOE
#define MAIN_CMD_Pin        GPIO_PIN_10
#define MAIN_CMD_GPIO_Port  GPIOE

#define LED_HEARTBEAT_Pin   GPIO_PIN_12
#define LED_DROGUE_Pin      GPIO_PIN_13
#define LED_FAULT_Pin       GPIO_PIN_14
#define LED_MAIN_Pin        GPIO_PIN_15
#define LED_GPIO_Port       GPIOD

#define MPU9250_INT_Pin     GPIO_PIN_7
#define MPU9250_INT_GPIO_Port GPIOE
#define ADXL375_INT_Pin     GPIO_PIN_8
#define ADXL375_INT_GPIO_Port GPIOE

extern SPI_HandleTypeDef hspi2;
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef htim2;

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif
