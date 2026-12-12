#include "ms5611.h"

#include "stm32f4xx_hal.h"
#include <math.h>
#include <string.h>

#define MS5611_CMD_RESET       0x1EU
#define MS5611_CMD_ADC_READ    0x00U
#define MS5611_CMD_CONV_D1     0x40U
#define MS5611_CMD_CONV_D2     0x50U
#define MS5611_CMD_PROM_READ   0xA0U
#define MS5611_OSR_1024        0x04U
#define MS5611_CONV_DELAY_MS   3U

static bool ms5611_command(const spi_device_t *dev, uint8_t cmd)
{
  return spi_bus_write(dev, &cmd, 1U, 20U) == SPI_BUS_OK;
}

static bool ms5611_read_adc(const spi_device_t *dev, uint32_t *adc)
{
  uint8_t tx[4] = { MS5611_CMD_ADC_READ, 0xFFU, 0xFFU, 0xFFU };
  uint8_t rx[4] = { 0U };

  if (spi_bus_transfer(dev, tx, rx, sizeof(tx), 20U) != SPI_BUS_OK) {
    return false;
  }

  *adc = ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
  return true;
}

static bool ms5611_read_prom_word(const spi_device_t *dev, uint8_t index, uint16_t *word)
{
  uint8_t tx[3] = { (uint8_t)(MS5611_CMD_PROM_READ + (index * 2U)), 0xFFU, 0xFFU };
  uint8_t rx[3] = { 0U };

  if (spi_bus_transfer(dev, tx, rx, sizeof(tx), 20U) != SPI_BUS_OK) {
    return false;
  }

  *word = ((uint16_t)rx[1] << 8) | rx[2];
  return true;
}

static uint8_t ms5611_crc4(uint16_t prom[8])
{
  uint16_t n_rem = 0U;
  uint16_t crc_read = prom[7] & 0x000FU;

  prom[7] &= 0xFFF0U;
  for (uint8_t cnt = 0U; cnt < 16U; cnt++) {
    if ((cnt & 1U) == 1U) {
      n_rem ^= (uint16_t)(prom[cnt >> 1] & 0x00FFU);
    } else {
      n_rem ^= (uint16_t)(prom[cnt >> 1] >> 8);
    }
    for (uint8_t bit = 8U; bit > 0U; bit--) {
      if ((n_rem & 0x8000U) != 0U) {
        n_rem = (uint16_t)((n_rem << 1) ^ 0x3000U);
      } else {
        n_rem <<= 1;
      }
    }
  }
  prom[7] |= crc_read;
  return (uint8_t)((n_rem >> 12) & 0x000FU);
}

bool ms5611_init(const spi_device_t *dev, ms5611_t *baro)
{
  if (!baro) {
    return false;
  }

  memset(baro, 0, sizeof(*baro));
  baro->reference_pressure_pa = 101325.0f;

  if (!ms5611_command(dev, MS5611_CMD_RESET)) {
    return false;
  }
  HAL_Delay(3U);

  for (uint8_t i = 0U; i < 8U; i++) {
    if (!ms5611_read_prom_word(dev, i, &baro->prom[i])) {
      return false;
    }
  }

  uint16_t prom_copy[8];
  memcpy(prom_copy, baro->prom, sizeof(prom_copy));
  const uint8_t crc_calc = ms5611_crc4(prom_copy);
  const uint8_t crc_read = (uint8_t)(baro->prom[7] & 0x000FU);
  if (crc_calc != crc_read) {
    return false;
  }

  baro->healthy = ms5611_read(dev, baro);
  return baro->healthy;
}

bool ms5611_read(const spi_device_t *dev, ms5611_t *baro)
{
  uint32_t d1 = 0U;
  uint32_t d2 = 0U;

  if (!baro) {
    return false;
  }

  if (!ms5611_command(dev, (uint8_t)(MS5611_CMD_CONV_D1 | MS5611_OSR_1024))) {
    baro->healthy = false;
    return false;
  }
  HAL_Delay(MS5611_CONV_DELAY_MS);
  if (!ms5611_read_adc(dev, &d1)) {
    baro->healthy = false;
    return false;
  }

  if (!ms5611_command(dev, (uint8_t)(MS5611_CMD_CONV_D2 | MS5611_OSR_1024))) {
    baro->healthy = false;
    return false;
  }
  HAL_Delay(MS5611_CONV_DELAY_MS);
  if (!ms5611_read_adc(dev, &d2)) {
    baro->healthy = false;
    return false;
  }

  int64_t dt = (int64_t)d2 - ((int64_t)baro->prom[5] * 256LL);
  int64_t temp = 2000LL + (dt * (int64_t)baro->prom[6]) / 8388608LL;
  int64_t off = ((int64_t)baro->prom[2] * 65536LL) + (((int64_t)baro->prom[4] * dt) / 128LL);
  int64_t sens = ((int64_t)baro->prom[1] * 32768LL) + (((int64_t)baro->prom[3] * dt) / 256LL);

  if (temp < 2000LL) {
    const int64_t t2 = (dt * dt) / 2147483648LL;
    const int64_t temp_minus = temp - 2000LL;
    int64_t off2 = (5LL * temp_minus * temp_minus) / 2LL;
    int64_t sens2 = (5LL * temp_minus * temp_minus) / 4LL;
    if (temp < -1500LL) {
      const int64_t temp_plus = temp + 1500LL;
      off2 += 7LL * temp_plus * temp_plus;
      sens2 += (11LL * temp_plus * temp_plus) / 2LL;
    }
    temp -= t2;
    off -= off2;
    sens -= sens2;
  }

  const int64_t pressure_pa = ((((int64_t)d1 * sens) / 2097152LL) - off) / 32768LL;

  baro->temperature_c = (float)temp / 100.0f;
  baro->pressure_pa = (float)pressure_pa;
  baro->altitude_m = ms5611_pressure_to_altitude_m(baro->pressure_pa, baro->reference_pressure_pa);
  baro->healthy = (baro->pressure_pa > 10000.0f) && (baro->pressure_pa < 120000.0f);
  return baro->healthy;
}

bool ms5611_calibrate_reference(const spi_device_t *dev, ms5611_t *baro, uint16_t samples)
{
  double sum = 0.0;
  uint16_t valid = 0U;

  if (!baro || (samples == 0U)) {
    return false;
  }

  for (uint16_t i = 0U; i < samples; i++) {
    if (ms5611_read(dev, baro)) {
      sum += baro->pressure_pa;
      valid++;
    }
  }

  if (valid == 0U) {
    return false;
  }

  baro->reference_pressure_pa = (float)(sum / (double)valid);
  baro->altitude_m = 0.0f;
  return true;
}

float ms5611_pressure_to_altitude_m(float pressure_pa, float reference_pressure_pa)
{
  if ((pressure_pa <= 0.0f) || (reference_pressure_pa <= 0.0f)) {
    return 0.0f;
  }
  return 44330.0f * (1.0f - powf(pressure_pa / reference_pressure_pa, 0.19029495f));
}
