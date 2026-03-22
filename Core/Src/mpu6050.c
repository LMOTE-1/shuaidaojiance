#include "mpu6050.h"

#include <stdio.h>
#include <string.h>

#define MPU6050_REG_WHO_AM_I (0x75U)
#define MPU6050_REG_PWR_MGMT1 (0x6BU)
#define MPU6050_REG_ACCEL_XOUT_H (0x3BU)

void MPU6050_Attach(MPU6050_Handle *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit)
{
  if (dev == NULL) {
    return;
  }

  dev->hi2c = hi2c;
  dev->dev_addr = ((uint16_t)addr_7bit) << 1;
}

HAL_StatusTypeDef MPU6050_ScanBus(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart)
{
  char msg[48];

  if (hi2c == NULL || huart == NULL) {
    return HAL_ERROR;
  }

  HAL_UART_Transmit(huart, (uint8_t *)"I2C Scan Start...\r\n", 18, 100);

  for (uint8_t addr = 1; addr < 128; addr++) {
    if (HAL_I2C_IsDeviceReady(hi2c, ((uint16_t)addr) << 1, 1, 50) == HAL_OK) {
      (void)sprintf(msg, "Found device at 0x%02X\r\n", addr);
      HAL_UART_Transmit(huart, (uint8_t *)msg, (uint16_t)strlen(msg), 100);
    }
  }

  HAL_UART_Transmit(huart, (uint8_t *)"Scan Done\r\n", 11, 100);
  return HAL_OK;
}

HAL_StatusTypeDef MPU6050_ReadWhoAmI(MPU6050_Handle *dev, uint8_t *who_am_i)
{
  if (dev == NULL || dev->hi2c == NULL || who_am_i == NULL) {
    return HAL_ERROR;
  }

  return HAL_I2C_Mem_Read(dev->hi2c,
                          dev->dev_addr,
                          MPU6050_REG_WHO_AM_I,
                          I2C_MEMADD_SIZE_8BIT,
                          who_am_i,
                          1,
                          100);
}

HAL_StatusTypeDef MPU6050_Init(MPU6050_Handle *dev)
{
  uint8_t data = 0x00U;

  if (dev == NULL || dev->hi2c == NULL) {
    return HAL_ERROR;
  }

  return HAL_I2C_Mem_Write(dev->hi2c,
                           dev->dev_addr,
                           MPU6050_REG_PWR_MGMT1,
                           I2C_MEMADD_SIZE_8BIT,
                           &data,
                           1,
                           100);
}

HAL_StatusTypeDef MPU6050_ReadAccelRaw(MPU6050_Handle *dev, int16_t *ax, int16_t *ay, int16_t *az)
{
  uint8_t buf[6];
  HAL_StatusTypeDef st;

  if (dev == NULL || dev->hi2c == NULL || ax == NULL || ay == NULL || az == NULL) {
    return HAL_ERROR;
  }

  st = HAL_I2C_Mem_Read(dev->hi2c,
                        dev->dev_addr,
                        MPU6050_REG_ACCEL_XOUT_H,
                        I2C_MEMADD_SIZE_8BIT,
                        buf,
                        6,
                        100);
  if (st != HAL_OK) {
    return st;
  }

  *ax = (int16_t)((buf[0] << 8) | buf[1]);
  *ay = (int16_t)((buf[2] << 8) | buf[3]);
  *az = (int16_t)((buf[4] << 8) | buf[5]);
  return HAL_OK;
}
