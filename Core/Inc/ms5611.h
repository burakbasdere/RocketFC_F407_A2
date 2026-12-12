#ifndef MS5611_H
#define MS5611_H

#include "spi_bus.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint16_t prom[8];
  float pressure_pa;
  float temperature_c;
  float altitude_m;
  float reference_pressure_pa;
  bool healthy;
} ms5611_t;

bool ms5611_init(const spi_device_t *dev, ms5611_t *baro);
bool ms5611_read(const spi_device_t *dev, ms5611_t *baro);
bool ms5611_calibrate_reference(const spi_device_t *dev, ms5611_t *baro, uint16_t samples);
float ms5611_pressure_to_altitude_m(float pressure_pa, float reference_pressure_pa);

#endif
