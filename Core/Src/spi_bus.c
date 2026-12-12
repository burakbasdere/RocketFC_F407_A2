#include "spi_bus.h"

#define SPI_BUS_DEFAULT_TIMEOUT_MS 20U

static void cs_write(const spi_device_t *dev, GPIO_PinState state)
{
  HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, state);
}

void spi_bus_init(void)
{
  spi_bus_deselect_all();
}

void spi_bus_deselect_all(void)
{
  HAL_GPIO_WritePin(MPU9250_CS_GPIO_Port, MPU9250_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(ADXL375_CS_GPIO_Port, ADXL375_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(MS5611_CS_GPIO_Port, MS5611_CS_Pin, GPIO_PIN_SET);
}

spi_bus_status_t spi_bus_transfer(const spi_device_t *dev, const uint8_t *tx, uint8_t *rx, uint16_t len, uint32_t timeout_ms)
{
  if ((dev == NULL) || (dev->hspi == NULL) || (tx == NULL) || (rx == NULL) || (len == 0U)) {
    return SPI_BUS_ERROR;
  }

  spi_bus_deselect_all();
  cs_write(dev, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(dev->hspi, (uint8_t *)tx, rx, len, timeout_ms);
  cs_write(dev, GPIO_PIN_SET);

  return (status == HAL_OK) ? SPI_BUS_OK : SPI_BUS_ERROR;
}

spi_bus_status_t spi_bus_write(const spi_device_t *dev, const uint8_t *tx, uint16_t len, uint32_t timeout_ms)
{
  if ((dev == NULL) || (dev->hspi == NULL) || (tx == NULL) || (len == 0U)) {
    return SPI_BUS_ERROR;
  }

  spi_bus_deselect_all();
  cs_write(dev, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_Transmit(dev->hspi, (uint8_t *)tx, len, timeout_ms);
  cs_write(dev, GPIO_PIN_SET);

  return (status == HAL_OK) ? SPI_BUS_OK : SPI_BUS_ERROR;
}

spi_bus_status_t spi_bus_read_register(const spi_device_t *dev, uint8_t reg, uint8_t *value)
{
  return spi_bus_read_registers(dev, reg, value, 1U);
}

spi_bus_status_t spi_bus_read_registers(const spi_device_t *dev, uint8_t reg, uint8_t *values, uint16_t len)
{
  uint8_t tx[32];
  uint8_t rx[32];

  if ((values == NULL) || (len == 0U) || (len > 31U)) {
    return SPI_BUS_ERROR;
  }

  tx[0] = reg | 0x80U;
  for (uint16_t i = 1U; i <= len; i++) {
    tx[i] = 0xFFU;
  }

  if (spi_bus_transfer(dev, tx, rx, (uint16_t)(len + 1U), SPI_BUS_DEFAULT_TIMEOUT_MS) != SPI_BUS_OK) {
    return SPI_BUS_ERROR;
  }

  for (uint16_t i = 0U; i < len; i++) {
    values[i] = rx[i + 1U];
  }

  return SPI_BUS_OK;
}

spi_bus_status_t spi_bus_write_register(const spi_device_t *dev, uint8_t reg, uint8_t value)
{
  uint8_t tx[2] = { (uint8_t)(reg & 0x7FU), value };
  return spi_bus_write(dev, tx, sizeof(tx), SPI_BUS_DEFAULT_TIMEOUT_MS);
}
