#include "mpu6050.h"
#include <math.h>

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c) {
    if (HAL_I2C_IsDeviceReady(hi2c, MPU6050_ADDR, 1, 1000) != HAL_OK) {
        return 0; // Không tìm th?y MPU6050
    }

    uint8_t data;

    // 1. Ðánh th?c MPU6050 (xóa bit sleep ? thanh ghi 0x6B)
    data = 0x00;
    HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, 0x6B, 1, &data, 1, 1000);

    // 2. C?u hình d?i do gia t?c ±8g t?i thanh ghi 0x1C (giá tr? 0x10)
    data = 0x10;
    HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, 0x1C, 1, &data, 1, 1000);

    return 1;
}

float MPU6050_ReadTotalG(I2C_HandleTypeDef *hi2c) {
    uint8_t rx_data[6];
    float totalG = 1.0f;

    // Ð?c 6 byte d? li?u gia t?c (t? thanh ghi 0x3B d?n 0x40)
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, 0x3B, 1, rx_data, 6, 1000) == HAL_OK) {
        int16_t AcX = (rx_data[0] << 8) | rx_data[1];
        int16_t AcY = (rx_data[2] << 8) | rx_data[3];
        int16_t AcZ = (rx_data[4] << 8) | rx_data[5];

        // V?i d?i ±8g, h? s? chia d? nh?y là 4096.0 LSB/g
        float ax = (float)AcX / 4096.0f;
        float ay = (float)AcY / 4096.0f;
        float az = (float)AcZ / 4096.0f;

        // Tính gia t?c t?ng h?p theo d?nh lý Pythagoras 3 chi?u
        totalG = sqrtf(ax * ax + ay * ay + az * az);
    }

    return totalG;
}