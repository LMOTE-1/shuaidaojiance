#ifndef __MPU6050_H
#define __MPU6050_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define MPU6050_DEFAULT_ADDR_7BIT (0x68U)

typedef struct {
  I2C_HandleTypeDef *hi2c;
  uint16_t dev_addr;
} MPU6050_Handle;

void MPU6050_Attach(MPU6050_Handle *dev, I2C_HandleTypeDef *hi2c, uint8_t addr_7bit);
HAL_StatusTypeDef MPU6050_ScanBus(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart);
HAL_StatusTypeDef MPU6050_ReadWhoAmI(MPU6050_Handle *dev, uint8_t *who_am_i);
HAL_StatusTypeDef MPU6050_Init(MPU6050_Handle *dev);
HAL_StatusTypeDef MPU6050_ReadAccelRaw(MPU6050_Handle *dev, int16_t *ax, int16_t *ay, int16_t *az);

#ifdef __cplusplus
}
#endif

#endif
