#include "bme280.h"
#include <math.h>

// Các h? s? hi?u chu?n (Calibration parameters) d?c t? chip
typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
    uint8_t  dig_H1;
    int16_t  dig_H2;
    uint8_t  dig_H3;
    int16_t  dig_H4;
    int16_t  dig_H5;
    int8_t   dig_H6;
} bme280_calib_data;

static bme280_calib_data calib;
static int32_t t_fine;

// Ð?c các h? s? hi?u chu?n t? BME280
static void read_calibration_data(I2C_HandleTypeDef *hi2c) {
    uint8_t rx[24];
    
    // Ð?c h? s? nhi?t d? và áp su?t t? 0x88 d?n 0x9F
    HAL_I2C_Mem_Read(hi2c, BME280_I2C_ADDR, 0x88, 1, rx, 24, 1000);
    calib.dig_T1 = (rx[1] << 8) | rx[0];
    calib.dig_T2 = (rx[3] << 8) | rx[2];
    calib.dig_T3 = (rx[5] << 8) | rx[4];
    calib.dig_P1 = (rx[7] << 8) | rx[6];
    calib.dig_P2 = (rx[9] << 8) | rx[8];
    calib.dig_P3 = (rx[11] << 8) | rx[10];
    calib.dig_P4 = (rx[13] << 8) | rx[12];
    calib.dig_P5 = (rx[15] << 8) | rx[14];
    calib.dig_P6 = (rx[17] << 8) | rx[16];
    calib.dig_P7 = (rx[19] << 8) | rx[18];
    calib.dig_P8 = (rx[21] << 8) | rx[20];
    calib.dig_P9 = (rx[23] << 8) | rx[22];

    // Ð?c h? s? d? ?m
    HAL_I2C_Mem_Read(hi2c, BME280_I2C_ADDR, 0xA1, 1, &calib.dig_H1, 1, 1000);
    
    uint8_t h2_h6[7];
    HAL_I2C_Mem_Read(hi2c, BME280_I2C_ADDR, 0xE1, 1, h2_h6, 7, 1000);
    calib.dig_H2 = (h2_h6[1] << 8) | h2_h6[0];
    calib.dig_H3 = h2_h6[2];
    calib.dig_H4 = (h2_h6[3] << 4) | (h2_h6[4] & 0x0F);
    calib.dig_H5 = (h2_h6[5] << 4) | (h2_h6[4] >> 4);
    calib.dig_H6 = (int8_t)h2_h6[6];
}

uint8_t BME280_Init(I2C_HandleTypeDef *hi2c) {
    uint8_t check;
    // Ki?m tra chip ID (ph?i tr? v? 0x60 d?i v?i BME280)
    if (HAL_I2C_Mem_Read(hi2c, BME280_I2C_ADDR, 0xD0, 1, &check, 1, 1000) != HAL_OK || check != 0x60) {
        return 0; // Không tìm th?y c?m bi?n
    }

    // C?u hình ch? d? ho?t d?ng: Oversampling x1 cho Humidity (Thanh ghi 0xF2)
    uint8_t data = 0x01;
    HAL_I2C_Mem_Write(hi2c, BME280_I2C_ADDR, 0xF2, 1, &data, 1, 1000);

    // C?u hình Oversampling x1 cho Temp & Press, ch?n ch? d? Normal (Thanh ghi 0xF4)
    data = 0x27; // Temp x1, Press x1, Normal mode
    HAL_I2C_Mem_Write(hi2c, BME280_I2C_ADDR, 0xF4, 1, &data, 1, 1000);

    // Ð?c b?ng h? s? hi?u chu?n
    read_calibration_data(hi2c);
    return 1;
}

// Công th?c chu?n tính nhi?t d? t? Bosch
static int32_t bme280_compensate_T_int32(int32_t adc_T) {
    int32_t var1, var2, T;
    var1 = ((((adc_T >> 3) - ((int32_t)calib.dig_T1 << 1))) * ((int32_t)calib.dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)calib.dig_T1)) * ((adc_T >> 4) - ((int32_t)calib.dig_T1))) >> 12) * ((int32_t)calib.dig_T3)) >> 14;
    t_fine = var1 + var2;
    T = (t_fine * 5 + 128) >> 8;
    return T;
}

// Công th?c chu?n tính áp su?t t? Bosch
static uint32_t bme280_compensate_P_int64(int32_t adc_P) {
    int64_t var1, var2, p;
    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)calib.dig_P6;
    var2 = var2 + ((var1 * (int64_t)calib.dig_P5) << 17);
    var2 = var2 + (((int64_t)calib.dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)calib.dig_P3) >> 8) + ((var1 * (int64_t)calib.dig_P2) << 12);
    var1 = (((int64_t)1 << 47) + var1) * ((int64_t)calib.dig_P1) >> 33;
    if (var1 == 0) {
        return 0; 
    }
    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)calib.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)calib.dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)calib.dig_P7) << 4);
    return (uint32_t)(p >> 8);
}

// Công th?c chu?n tính d? ?m t? Bosch
static uint32_t bme280_compensate_H_int32(int32_t adc_H) {
    int32_t v_x1_u32r;
    v_x1_u32r = (t_fine - ((int32_t)76800));
    v_x1_u32r = (((((adc_H << 14) - (((int32_t)calib.dig_H2) << 20)) - (((int32_t)calib.dig_H6) * v_x1_u32r)) >> 10) * 
                (((((((v_x1_u32r * ((int32_t)calib.dig_H3)) >> 11) + (((int32_t)calib.dig_H5) << 10)) >> 10) + 
                ((int32_t)2097152)) * ((int32_t)calib.dig_H4)) + 8192) >> 14));
    v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * ((int32_t)calib.dig_H1)) >> 4));
    v_x1_u32r = v_x1_u32r < 0 ? 0 : v_x1_u32r;
    v_x1_u32r = v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r;
    return (uint32_t)(v_x1_u32r >> 12);
}

void BME280_ReadAll(I2C_HandleTypeDef *hi2c, float *temperature, float *pressure, float *humidity) {
    uint8_t rx[8];
    // Ð?c 8 byte d? li?u thô (Pressure: 3 bytes, Temp: 3 bytes, Humidity: 2 bytes) t? thanh ghi 0xF7
    if (HAL_I2C_Mem_Read(hi2c, BME280_I2C_ADDR, 0xF7, 1, rx, 8, 1000) == HAL_OK) {
        int32_t adc_P = (rx[0] << 12) | (rx[1] << 4) | (rx[2] >> 4);
        int32_t adc_T = (rx[3] << 12) | (rx[4] << 4) | (rx[5] >> 4);
        int32_t adc_H = (rx[6] << 8) | rx[7];

        int32_t temp_raw = bme280_compensate_T_int32(adc_T);
        uint32_t press_raw = bme280_compensate_P_int64(adc_P);
        uint32_t hum_raw = bme280_compensate_H_int32(adc_H);

        *temperature = (float)temp_raw / 100.0f;
        *pressure = (float)press_raw / 256.0f / 100.0f; // Ð?i ra hPa
        *humidity = (float)hum_raw / 1024.0f;          // Ð?i ra %
    } else {
        *temperature = 0.0f;
        *pressure = 0.0f;
        *humidity = 0.0f;
    }
}