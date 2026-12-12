#include "adxl375.h"

#include "stm32f4xx_hal.h"

#define ADXL375_REG_DEVID       0x00U
#define ADXL375_REG_BW_RATE     0x2CU
#define ADXL375_REG_POWER_CTL   0x2DU
#define ADXL375_REG_DATA_FORMAT 0x31U
#define ADXL375_REG_DATAX0      0x32U

#define ADXL375_SPI_READ        0x80U
#define ADXL375_SPI_MULTIBYTE   0x40U
#define ADXL375_SCALE_G_PER_LSB 0.049f

static int16_t le16(const uint8_t *buf)
{
  return (int16_t)((uint16_t)buf[1] << 8 | (uint16_t)buf[0]);
}

static bool adxl375_read_bytes(const spi_device_t *dev, uint8_t reg, uint8_t *data, uint16_t len)
{
  uint8_t tx[8];
  uint8_t rx[8];

  if ((len == 0U) || (len > 7U)) {
    return false;
  }

  tx[0] = reg | ADXL375_SPI_READ | ((len > 1U) ? ADXL375_SPI_MULTIBYTE : 0U);
  for (uint16_t i = 1U; i <= len; i++) {
    tx[i] = 0xFFU;
  }

  if (spi_bus_transfer(dev, tx, rx, (uint16_t)(len + 1U), 20U) != SPI_BUS_OK) {
    return false;
  }

  for (uint16_t i = 0U; i < len; i++) {
    data[i] = rx[i + 1U];
  }

  return true;
}

bool adxl375_init(const spi_device_t *dev, adxl375_sample_t *sample)
{
  uint8_t id = 0U;

  if (!sample) {
    return false;
  }

  sample->healthy = false;
  if (!adxl375_read_bytes(dev, ADXL375_REG_DEVID, &id, 1U)) {
    return false;
  }
  sample->device_id = id;
  if (id != ADXL375_DEVID_EXPECTED) {
    return false;
  }

  if (spi_bus_write_register(dev, ADXL375_REG_BW_RATE, 0x0DU) != SPI_BUS_OK) {
    return false;
  }
  if (spi_bus_write_register(dev, ADXL375_REG_DATA_FORMAT, 0x0BU) != SPI_BUS_OK) {
    return false;
  }
  if (spi_bus_write_register(dev, ADXL375_REG_POWER_CTL, 0x08U) != SPI_BUS_OK) {
    return false;
  }
  HAL_Delay(10U);

  sample->healthy = adxl375_read(dev, sample);
  return sample->healthy;
}

bool adxl375_read(const spi_device_t *dev, adxl375_sample_t *sample)
{
  uint8_t data[6];

  if (!sample) {
    return false;
  }

  if (!adxl375_read_bytes(dev, ADXL375_REG_DATAX0, data, sizeof(data))) {
    sample->healthy = false;
    return false;
  }

  sample->accel_g[0] = (float)le16(&data[0]) * ADXL375_SCALE_G_PER_LSB;
  sample->accel_g[1] = (float)le16(&data[2]) * ADXL375_SCALE_G_PER_LSB;
  sample->accel_g[2] = (float)le16(&data[4]) * ADXL375_SCALE_G_PER_LSB;
  sample->healthy = true;
  return true;
}
