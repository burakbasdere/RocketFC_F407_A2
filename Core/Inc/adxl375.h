#ifndef ADXL375_H
#define ADXL375_H

#include "spi_bus.h"
#include <stdbool.h>
#include <stdint.h>

#define ADXL375_DEVID_EXPECTED 0xE5U

typedef struct {
  float accel_g[3];
  uint8_t device_id;
  bool healthy;
} adxl375_sample_t;

bool adxl375_init(const spi_device_t *dev, adxl375_sample_t *sample);
bool adxl375_read(const spi_device_t *dev, adxl375_sample_t *sample);

#endif
