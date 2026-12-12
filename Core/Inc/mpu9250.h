#ifndef MPU9250_H
#define MPU9250_H

#include "spi_bus.h"
#include <stdbool.h>
#include <stdint.h>

#define MPU9250_WHO_AM_I_EXPECTED 0x71U

typedef struct {
  float accel_g[3];
  float gyro_dps[3];
  float temperature_c;
  uint8_t who_am_i;
  bool healthy;
} mpu9250_sample_t;

bool mpu9250_init(const spi_device_t *dev, mpu9250_sample_t *sample);
bool mpu9250_read(const spi_device_t *dev, mpu9250_sample_t *sample);

#endif
