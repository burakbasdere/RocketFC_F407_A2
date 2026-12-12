#include "mpu9250.h"

#include "stm32f4xx_hal.h"

#define MPU9250_REG_ACCEL_XOUT_H  0x3BU
#define MPU9250_REG_CONFIG        0x1AU
#define MPU9250_REG_GYRO_CONFIG   0x1BU
#define MPU9250_REG_ACCEL_CONFIG  0x1CU
#define MPU9250_REG_ACCEL_CONFIG2 0x1DU
#define MPU9250_REG_USER_CTRL     0x6AU
#define MPU9250_REG_PWR_MGMT_1    0x6BU
#define MPU9250_REG_WHO_AM_I      0x75U

static int16_t be16(const uint8_t *buf)
{
  return (int16_t)((uint16_t)buf[0] << 8 | (uint16_t)buf[1]);
}

bool mpu9250_init(const spi_device_t *dev, mpu9250_sample_t *sample)
{
  uint8_t who = 0U;

  if (!sample) {
    return false;
  }

  sample->healthy = false;
  if (spi_bus_read_register(dev, MPU9250_REG_WHO_AM_I, &who) != SPI_BUS_OK) {
    return false;
  }
  sample->who_am_i = who;
  if (who != MPU9250_WHO_AM_I_EXPECTED) {
    return false;
  }

  (void)spi_bus_write_register(dev, MPU9250_REG_PWR_MGMT_1, 0x80U);
  HAL_Delay(100U);
  if (spi_bus_write_register(dev, MPU9250_REG_PWR_MGMT_1, 0x01U) != SPI_BUS_OK) {
    return false;
  }
  (void)spi_bus_write_register(dev, MPU9250_REG_USER_CTRL, 0x10U);
  (void)spi_bus_write_register(dev, MPU9250_REG_CONFIG, 0x03U);
  (void)spi_bus_write_register(dev, MPU9250_REG_GYRO_CONFIG, 0x18U);
  (void)spi_bus_write_register(dev, MPU9250_REG_ACCEL_CONFIG, 0x18U);
  (void)spi_bus_write_register(dev, MPU9250_REG_ACCEL_CONFIG2, 0x03U);
  HAL_Delay(10U);

  sample->healthy = mpu9250_read(dev, sample);
  return sample->healthy;
}

bool mpu9250_read(const spi_device_t *dev, mpu9250_sample_t *sample)
{
  uint8_t data[14];

  if (!sample) {
    return false;
  }

  if (spi_bus_read_registers(dev, MPU9250_REG_ACCEL_XOUT_H, data, sizeof(data)) != SPI_BUS_OK) {
    sample->healthy = false;
    return false;
  }

  const int16_t ax = be16(&data[0]);
  const int16_t ay = be16(&data[2]);
  const int16_t az = be16(&data[4]);
  const int16_t temp = be16(&data[6]);
  const int16_t gx = be16(&data[8]);
  const int16_t gy = be16(&data[10]);
  const int16_t gz = be16(&data[12]);

  sample->accel_g[0] = (float)ax / 2048.0f;
  sample->accel_g[1] = (float)ay / 2048.0f;
  sample->accel_g[2] = (float)az / 2048.0f;
  sample->temperature_c = ((float)temp / 333.87f) + 21.0f;
  sample->gyro_dps[0] = (float)gx / 16.4f;
  sample->gyro_dps[1] = (float)gy / 16.4f;
  sample->gyro_dps[2] = (float)gz / 16.4f;
  sample->healthy = true;
  return true;
}
