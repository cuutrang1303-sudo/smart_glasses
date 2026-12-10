#ifndef BME280_H
#define BME280_H

#include "main.h"

// Ð?a ch? I2C c?a BME280 (thu?ng là 0x76 ho?c 0x77, d?ch trái 1 bit cho HAL)
#define BME280_I2C_ADDR (0x76 << 1)

// Các hàm giao ti?p chính
uint8_t BME280_Init(I2C_HandleTypeDef *hi2c);
void BME280_ReadAll(I2C_HandleTypeDef *hi2c, float *temperature, float *pressure, float *humidity);

#endif