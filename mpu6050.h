#ifndef MPU6050_H
#define MPU6050_H

#include "main.h"

#ifndef MPU6050_ADDR
#define MPU6050_ADDR (0x68 << 1)
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Kh?i t?o và dánh th?c MPU6050, cài d?t d?i do ±8g
 * @param  *hi2c: Con tr? c?u hình I2C (ví d? &hi2c1)
 * @retval 1 n?u thành công, 0 n?u th?t b?i
 */
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);

/**
 * @brief  Ð?c gia t?c t?ng h?p (g) t? MPU6050
 * @param  *hi2c: Con tr? c?u hình I2C
 * @retval Giá tr? gia t?c t?ng h?p (totalG)
 */
float MPU6050_ReadTotalG(I2C_HandleTypeDef *hi2c);

#ifdef __cplusplus
}
#endif

#endif