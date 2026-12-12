#ifndef SPI_BUS_H
#define SPI_BUS_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  SPI_HandleTypeDef *hspi;
  GPIO_TypeDef *cs_port;
  uint16_t cs_pin;
  const char *name;
} spi_device_t;

typedef enum {
  SPI_BUS_OK = 0,
  SPI_BUS_ERROR
} spi_bus_status_t;

void spi_bus_init(void);
void spi_bus_deselect_all(void);
spi_bus_status_t spi_bus_transfer(const spi_device_t *dev, const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_ms);
spi_bus_status_t spi_bus_write(const spi_device_t *dev, const uint8_t *tx, uint16_t len, uint32_t timeout_ms);
spi_bus_status_t spi_bus_read_register(const spi_device_t *dev, uint8_t reg, uint8_t *value);
spi_bus_status_t spi_bus_read_registers(const spi_device_t *dev, uint8_t reg, uint8_t *values, uint16_t len);
spi_bus_status_t spi_bus_write_register(const spi_device_t *dev, uint8_t reg, uint8_t value);

#endif
