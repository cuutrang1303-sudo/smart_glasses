
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : SMART GLASSES - Fall Detection + GPS + UART1
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "rtc.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

#include "ssd1306.h"
#include "fonts.h"
#include "bme280.h"
#include "mpu6050.h"
/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

volatile float totalG = 1.0f;
volatile float temperature = 25.0f;
volatile float humidity = 50.0f;
volatile float pressure = 1013.25f;

volatile int isFall = 0;
volatile int fall_latched = 0;

uint32_t fall_display_tick = 0;
#define FALL_DISPLAY_MS 30000UL

/* Trang thai khoi tao thiet bi */
static uint8_t mpu_ok = 0;
static uint8_t oled_ok = 0;

/* Chu ky UART1 va chu ky xu ly cam bien */
static uint32_t uart1_tick = 0;
static uint32_t mpuTick = 0;
uint32_t lastTick = 0;

/* Bien the thao */
float speed = 0.0f;
float distance = 0.0f;
float calories = 0.0f;
uint32_t step_count = 0;

uint8_t step_state = 0;
uint32_t last_step_tick = 0;
/* Toc do fallback tu MPU6050: cua so truot 10 giay */
#define STEP_LENGTH_M       0.70f   /* Hieu chuan ban dau: 0,70 m/buoc */
#define SPEED_WINDOW_SEC    10U
static uint32_t speed_step_bins[SPEED_WINDOW_SEC] = {0};
static uint8_t speed_bin_index = 0;
static uint8_t speed_valid_seconds = 0;
static uint32_t speed_bin_tick = 0;

/* GPS UART2 */
#define GPS_LINE_SIZE 128U
#define GPS_TIMEOUT_MS 3000UL
#define GPS_POSITION_MAX_AGE_MS 3000UL

static char gps_rx_buf[GPS_LINE_SIZE];
static char gps_ready_buf[GPS_LINE_SIZE];
static uint8_t gps_rx_data;

static volatile uint16_t gps_index = 0;
static volatile uint8_t gps_line_ready = 0;
static volatile uint32_t gps_last_byte_tick = 0;

static uint32_t gps_last_valid_tick = 0;
static float gps_speed = 0.0f;
static volatile int gps_fixed = 0;

/* Toa do GPS hien tai */
static int32_t gps_lat_e6 = 0;
static int32_t gps_lon_e6 = 0;
static uint8_t gps_position_valid = 0;
static uint32_t gps_last_position_tick = 0;

/* Toa do duoc chot tai thoi diem tai nan */
static int32_t accident_lat_e6 = 0;
static int32_t accident_lon_e6 = 0;
static uint8_t accident_location_valid = 0;

/* RTC */
char date_str[16] = "12/12/2026";
char time_str[16] = "11:13:00";

RTC_TimeTypeDef sTime = {0};
RTC_DateTypeDef sDate = {0};

/* Gia toc 3 truc */
float ax = 0.0f;
float ay = 0.0f;
float az = 1.0f;

/* Goc nghieng */
float tiltAngle = 0.0f;

/* Trang thai cam bien */
uint8_t accelValid = 0;

/* Phat hien tai nan */
uint8_t shockDetected = 0;
uint32_t shockTick = 0;
static uint8_t tiltCount = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
void BME280_Read(I2C_HandleTypeDef *hi2c,
                 float *temp,
                 float *hum,
                 float *press);

void UART1_SendData(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Ve icon WiFi */
void Draw_WiFi_Icon(uint16_t x, uint16_t y,
                    SSD1306_COLOR_t color)
{
    SSD1306_DrawPixel(x + 5, y + 8, color);
    SSD1306_DrawPixel(x + 6, y + 8, color);
    SSD1306_DrawLine(x + 4, y + 6, x + 7, y + 6, color);
    SSD1306_DrawPixel(x + 2, y + 4, color);
    SSD1306_DrawLine(x + 3, y + 3, x + 8, y + 3, color);
    SSD1306_DrawPixel(x + 9, y + 4, color);
    SSD1306_DrawPixel(x + 0, y + 1, color);
    SSD1306_DrawLine(x + 1, y + 0, x + 10, y + 0, color);
    SSD1306_DrawPixel(x + 11, y + 1, color);
}

/* Kiem tra checksum NMEA */
static uint8_t GPS_ChecksumOK(const char *line)
{
    if (line[0] != '$') return 0;

    uint8_t crc = 0;
    const char *p = line + 1;

    while (*p && *p != '*')
    {
        crc ^= (uint8_t)*p++;
    }

    if (*p != '*' || !p[1] || !p[2]) return 0;

    char hex[3] = {p[1], p[2], '\0'};
    char *end = NULL;

    unsigned long expected = strtoul(hex, &end, 16);

    return (end == hex + 2 &&
            expected <= 255UL &&
            crc == (uint8_t)expected);
}

/* Tach cac truong RMC */
static uint8_t GPS_SplitFields(char *line,
                               char **fields,
                               uint8_t max_fields)
{
    uint8_t count = 0;
    char *p = line;

    if (!max_fields) return 0;

    fields[count++] = p;

    while (*p && count < max_fields)
    {
        if (*p == '*')
        {
            *p = '\0';
            break;
        }

        if (*p == ',')
        {
            *p = '\0';
            fields[count++] = p + 1;
        }

        p++;
    }

    return count;
}

/* Chuyen toa do NMEA sang do thap phan x 1.000.000 */
static uint8_t GPS_ParseCoordinate(const char *raw,
                                  char hemisphere,
                                  uint8_t latitude,
                                  int32_t *out)
{
    if (!raw || !*raw || !out) return 0;

    char *end = NULL;
    double nmea = strtod(raw, &end);

    if (end == raw ||
        *end != '\0' ||
        !isfinite(nmea) ||
        nmea < 0.0)
    {
        return 0;
    }

    int32_t degrees = (int32_t)(nmea / 100.0);
    double minutes = nmea - (double)degrees * 100.0;

    if (minutes < 0.0 || minutes >= 60.0) return 0;

    if (latitude)
    {
        if (hemisphere != 'N' && hemisphere != 'S') return 0;

        if (degrees > 90 ||
            (degrees == 90 && minutes > 0.0))
        {
            return 0;
        }
    }
    else
    {
        if (hemisphere != 'E' && hemisphere != 'W') return 0;

        if (degrees > 180 ||
            (degrees == 180 && minutes > 0.0))
        {
            return 0;
        }
    }

    double scaled =
        ((double)degrees + minutes / 60.0) * 1000000.0;

    int32_t value = (int32_t)(scaled + 0.5);

    if (hemisphere == 'S' || hemisphere == 'W')
    {
        value = -value;
    }

    *out = value;
    return 1;
}

/* Lay 2 chu so tu chuoi GPS */
static uint8_t GPS_Get2Digits(const char *p, uint8_t *value)
{
    if (p == NULL || value == NULL ||
        p[0] < '0' || p[0] > '9' ||
        p[1] < '0' || p[1] > '9')
    {
        return 0;
    }

    *value = (uint8_t)((p[0] - '0') * 10 + (p[1] - '0'));
    return 1;
}

/* Kiem tra nam nhuan */
static uint8_t GPS_IsLeapYear(uint16_t year)
{
    return ((year % 400U == 0U) ||
            ((year % 4U == 0U) && (year % 100U != 0U)));
}

/* So ngay trong thang */
static uint8_t GPS_DaysInMonth(uint16_t year, uint8_t month)
{
    static const uint8_t days[12] =
    {
        31, 28, 31, 30, 31, 30,
        31, 31, 30, 31, 30, 31
    };

    if (month < 1U || month > 12U)
        return 0;

    if (month == 2U && GPS_IsLeapYear(year))
        return 29;

    return days[month - 1U];
}

/* Tinh thu trong tuan: HAL dung Monday=1 ... Sunday=7 */
static uint8_t GPS_GetWeekDay(uint16_t year,
                              uint8_t month,
                              uint8_t day)
{
    static const uint8_t offset[12] =
    {
        0, 3, 2, 5, 0, 3,
        5, 1, 4, 6, 2, 4
    };

    uint16_t y = year;
    uint8_t weekday;

    if (month < 3U)
        y--;

    weekday = (uint8_t)((y + y / 4U - y / 100U + y / 400U +
                         offset[month - 1U] + day) % 7U);

    return (weekday == 0U) ? RTC_WEEKDAY_SUNDAY : weekday;
}

/* Dong bo RTC tu ngay gio GPS (UTC -> gio Viet Nam UTC+7).
   Chi dong bo lan dau va sau moi 6 gio. */
static uint8_t GPS_SyncRTCFromUTC(const char *gps_time,
                                  const char *gps_date)
{
    static uint8_t rtc_gps_synced = 0;
    static uint32_t rtc_last_sync_tick = 0;

    RTC_TimeTypeDef rtcTime = {0};
    RTC_DateTypeDef rtcDate = {0};

    uint8_t hour, minute, second;
    uint8_t day, month, year2;
    uint16_t year;

    if (rtc_gps_synced &&
        (uint32_t)(HAL_GetTick() - rtc_last_sync_tick) < 21600000UL)
    {
        return 1;
    }

    if (gps_time == NULL || gps_date == NULL)
        return 0;

    /* GPS time: hhmmss.sss */
    if (!GPS_Get2Digits(&gps_time[0], &hour) ||
        !GPS_Get2Digits(&gps_time[2], &minute) ||
        !GPS_Get2Digits(&gps_time[4], &second))
    {
        return 0;
    }

    /* GPS date: ddmmyy */
    if (!GPS_Get2Digits(&gps_date[0], &day) ||
        !GPS_Get2Digits(&gps_date[2], &month) ||
        !GPS_Get2Digits(&gps_date[4], &year2))
    {
        return 0;
    }

    year = 2000U + year2;

    if (hour > 23U || minute > 59U || second > 59U ||
        month < 1U || month > 12U ||
        day < 1U || day > GPS_DaysInMonth(year, month))
    {
        return 0;
    }

    /* Cong 7 gio de chuyen UTC sang gio Viet Nam. */
    hour = (uint8_t)(hour + 7U);

    if (hour >= 24U)
    {
        hour = (uint8_t)(hour - 24U);
        day++;

        if (day > GPS_DaysInMonth(year, month))
        {
            day = 1U;
            month++;

            if (month > 12U)
            {
                month = 1U;
                year++;
            }
        }
    }

    if (year < 2000U || year > 2099U)
        return 0;

    rtcTime.Hours = hour;
    rtcTime.Minutes = minute;
    rtcTime.Seconds = second;


    rtcDate.Date = day;
    rtcDate.Month = month;
    rtcDate.Year = (uint8_t)(year - 2000U);
    rtcDate.WeekDay = GPS_GetWeekDay(year, month, day);

    if (HAL_RTC_SetTime(&hrtc, &rtcTime, RTC_FORMAT_BIN) != HAL_OK)
        return 0;

    if (HAL_RTC_SetDate(&hrtc, &rtcDate, RTC_FORMAT_BIN) != HAL_OK)
        return 0;

    rtc_gps_synced = 1U;
    rtc_last_sync_tick = HAL_GetTick();

    return 1U;
}

/* Xu ly ban tin GPS RMC */
static void GPS_ProcessLine(char *line)
{
    if (strncmp(line, "$GPRMC,", 7) != 0 &&
        strncmp(line, "$GNRMC,", 7) != 0)
    {
        return;
    }

    if (!GPS_ChecksumOK(line)) return;

    char *field[13] = {0};

    uint8_t count = GPS_SplitFields(line, field, 13);

    if (count < 10 ||
        !field[1] || !field[2] || !field[9] ||
        field[2][0] != 'A')
    {
        gps_fixed = 0;
        gps_speed = 0.0f;
        gps_position_valid = 0;
        return;
    }

    int32_t lat, lon;

    if (!GPS_ParseCoordinate(field[3], field[4][0], 1, &lat) ||
        !GPS_ParseCoordinate(field[5], field[6][0], 0, &lon))
    {
        gps_fixed = 0;
        gps_speed = 0.0f;
        gps_position_valid = 0;
        return;
    }

    float knots = 0.0f;

    if (field[7] && field[7][0])
    {
        char *end = NULL;
        float parsed = strtof(field[7], &end);

        if (end != field[7] &&
            *end == '\0' &&
            isfinite(parsed) &&
            parsed >= 0.0f &&
            parsed < 1000.0f)
        {
            knots = parsed;
        }
    }

    gps_lat_e6 = lat;
    gps_lon_e6 = lon;

    gps_speed = knots * 1.852f;

    gps_fixed = 1;
    gps_position_valid = 1;

    gps_last_valid_tick = HAL_GetTick();
    gps_last_position_tick = gps_last_valid_tick;

    /* Dong bo ngay gio RTC tu ban tin GPS RMC hop le. */
    GPS_SyncRTCFromUTC(field[1], field[9]);
}

/* Dinh dang toa do GPS */
static void GPS_FormatCoordinate(char *dest,
                                 size_t dest_size,
                                 int32_t micro)
{
    int64_t v = micro;
    const char *sign = "";

    if (v < 0)
    {
        sign = "-";
        v = -v;
    }

    snprintf(dest, dest_size, "%s%ld.%06ld",
             sign,
             (long)(v / 1000000LL),
             (long)(v % 1000000LL));
}

/* =========================================================
   GUI DU LIEU UART1 SANG ESP32-S3
   Chu ky goi ham: 500 ms
   ========================================================= */
void UART1_SendData(void)
{
    char uart_buf[192];
    char lat_text[20];
    char lon_text[20];

    int g_int = (int)(totalG * 100.0f);
    int t_int = (int)(temperature * 10.0f);
    int h_int = (int)(humidity * 10.0f);
    int p_int = (int)(pressure * 10.0f);

    int len = snprintf(
        uart_buf,
        sizeof(uart_buf),
        "G:%d,T:%d,H:%d,P:%d,FALL:%d,STEP:%lu,GPS:%d",
        g_int,
        t_int,
        h_int,
        p_int,
        fall_latched,
        (unsigned long)step_count,
        gps_fixed
    );

    if (len <= 0 || len >= (int)sizeof(uart_buf))
    {
        return;
    }

    /*
       Neu dang co tai nan va da chot duoc toa do,
       uu tien gui toa do tai thoi diem tai nan.

       Neu khong co tai nan, gui toa do GPS hien tai
       khi GPS dang co fix.
    */
    if (fall_latched && accident_location_valid)
    {
        GPS_FormatCoordinate(
            lat_text,
            sizeof(lat_text),
            accident_lat_e6
        );

        GPS_FormatCoordinate(
            lon_text,
            sizeof(lon_text),
            accident_lon_e6
        );
    }
    else if (gps_fixed && gps_position_valid)
    {
        GPS_FormatCoordinate(
            lat_text,
            sizeof(lat_text),
            gps_lat_e6
        );

        GPS_FormatCoordinate(
            lon_text,
            sizeof(lon_text),
            gps_lon_e6
        );
    }
    else
    {
        lat_text[0] = '\0';
        lon_text[0] = '\0';
    }

    if (lat_text[0] != '\0')
    {
        int n = snprintf(
            uart_buf + len,
            sizeof(uart_buf) - (size_t)len,
            ",LAT:%s,LON:%s",
            lat_text,
            lon_text
        );

        if (n <= 0 ||
            n >= (int)(sizeof(uart_buf) - (size_t)len))
        {
            return;
        }

        len += n;
    }

    int n = snprintf(
        uart_buf + len,
        sizeof(uart_buf) - (size_t)len,
        "\r\n"
    );

    if (n <= 0 ||
        n >= (int)(sizeof(uart_buf) - (size_t)len))
    {
        return;
    }

    len += n;

    HAL_UART_Transmit(
        &huart1,
        (uint8_t *)uart_buf,
        (uint16_t)len,
        100
    );
}

/* Ngat nhan UART2 - GPS */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        gps_last_byte_tick = HAL_GetTick();

        if (gps_rx_data == '$')
        {
            gps_index = 0;
            gps_rx_buf[gps_index++] = '$';
        }
        else if (gps_rx_data == '\n')
        {
            if (gps_index > 0 && !gps_line_ready)
            {
                gps_rx_buf[gps_index] = '\0';

                memcpy(
                    gps_ready_buf,
                    gps_rx_buf,
                    gps_index + 1U
                );

                gps_line_ready = 1;
            }

            gps_index = 0;
        }
        else if (gps_rx_data != '\r')
        {
            if (gps_index > 0 &&
                gps_index < GPS_LINE_SIZE - 1U)
            {
                gps_rx_buf[gps_index++] = (char)gps_rx_data;
            }
            else
            {
                gps_index = 0;
            }
        }

        HAL_UART_Receive_IT(
            &huart2,
            &gps_rx_data,
            1
        );
    }
}

/* Loi UART2 thi khoi dong lai nhan GPS */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        HAL_UART_Receive_IT(
            &huart2,
            &gps_rx_data,
            1
        );
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
    HAL_Init();

    SystemClock_Config();

    /* Khoi tao ngoai vi */
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();
    MX_I2C2_Init();
    MX_RTC_Init();
    MX_USART2_UART_Init();

    /* USER CODE BEGIN 2 */

    /*
       MPU6050:
       Neu khoi tao that bai, khong dung toan bo chuong trinh.
       UART1 van co the tiep tuc gui du lieu.
    */
    mpu_ok = MPU6050_Init(&hi2c1);

    /* Khoi tao BME280 */
    BME280_Init(&hi2c1);

    /* Khoi tao OLED */
    oled_ok = SSD1306_Init();

    /* Bat dau nhan GPS UART2 bang ngat */
    HAL_UART_Receive_IT(
        &huart2,
        &gps_rx_data,
        1
    );

    /* Man hinh khoi dong neu OLED khoi tao thanh cong */
    if (oled_ok)
    {
        SSD1306_Fill(SSD1306_COLOR_BLACK);

        SSD1306_GotoXY(2, 0);
        SSD1306_Puts(
            "SMART GLASSES",
            &Font_7x10,
            SSD1306_COLOR_WHITE
        );

        SSD1306_GotoXY(2, 20);
        SSD1306_Puts(
            "System Ready...",
            &Font_7x10,
            SSD1306_COLOR_WHITE
        );

        SSD1306_UpdateScreen();
    }

    HAL_Delay(1000);

    char oled_buf[32];
    char gps_work_buf[GPS_LINE_SIZE];

    speed_bin_tick = HAL_GetTick();
    lastTick = HAL_GetTick();
    mpuTick = HAL_GetTick();
    uart1_tick = HAL_GetTick();

    /* USER CODE END 2 */

    /* Infinite loop */
    while (1)
    {
        /* ==========================================
           1. UART1 - GUI DU LIEU DOC LAP MOI 500 ms
           ========================================== */
        if ((uint32_t)(HAL_GetTick() - uart1_tick) >= 500U)
        {
            uart1_tick = HAL_GetTick();

            UART1_SendData();
        }

        /* ==========================================
           2. XU LY DU LIEU GPS
           ========================================== */

        uint8_t have_gps_line = 0;

        __disable_irq();

        if (gps_line_ready)
        {
            memcpy(
                gps_work_buf,
                gps_ready_buf,
                GPS_LINE_SIZE
            );

            gps_line_ready = 0;
            have_gps_line = 1;
        }

        __enable_irq();

        if (have_gps_line)
        {
            GPS_ProcessLine(gps_work_buf);
        }

        /* GPS timeout */
        if ((uint32_t)(HAL_GetTick() - gps_last_valid_tick) >
            GPS_TIMEOUT_MS)
        {
            gps_fixed = 0;
            gps_speed = 0.0f;
            gps_position_valid = 0;
        }

        /* =====================================================
           MPU6050: LAY MAU RIENG 20 ms (50 Hz)
           Step counting va fall detection cung xu ly tai day.
           BME280, RTC, OLED van giu chu ky 500 ms ben duoi.
           ===================================================== */
        if ((uint32_t)(HAL_GetTick() - mpuTick) >= 20U)
        {
            mpuTick = HAL_GetTick();

            accelValid = 0;
            if (mpu_ok)
            {
                accelValid = MPU6050_ReadAccelG(&hi2c1, &ax, &ay, &az);
            }

            if (accelValid)
            {
                totalG = sqrtf(ax * ax + ay * ay + az * az);

                if (totalG > 0.1f)
                {
                    float cosTilt = az / totalG;
                    if (cosTilt > 1.0f) cosTilt = 1.0f;
                    if (cosTilt < -1.0f) cosTilt = -1.0f;
                    tiltAngle = acosf(cosTilt) * 180.0f / 3.14159265f;
                }

                /* Fall detection: shock + goc nghieng > 50 do */
                if (!fall_latched)
                {
                    if (!shockDetected && (totalG > 1.8f || totalG < 0.15f))
                    {
                        shockDetected = 1;
                        shockTick = HAL_GetTick();
                    }

                    if (tiltAngle > 90.0f)
                    {
                        if (tiltCount < 3U) tiltCount++;
                    }
                    else
                    {
                        tiltCount = 0;
                    }

                    if (shockDetected && tiltCount >= 3U &&
                        (uint32_t)(HAL_GetTick() - shockTick) <= 2000U)
                    {
                        fall_latched = 1;
                        isFall = 1;
                        fall_display_tick = HAL_GetTick();

                        accident_location_valid =
                            (gps_fixed && gps_position_valid &&
                             ((uint32_t)(HAL_GetTick() - gps_last_position_tick) <=
                              GPS_POSITION_MAX_AGE_MS));

                        if (accident_location_valid)
                        {
                            accident_lat_e6 = gps_lat_e6;
                            accident_lon_e6 = gps_lon_e6;
                        }

                        tiltCount = 0;
                        shockDetected = 0;
                    }

                    if (shockDetected &&
                        (uint32_t)(HAL_GetTick() - shockTick) > 2000U)
                    {
                        shockDetected = 0;
                        tiltCount = 0;
                    }
                }

                /* Dem buoc tren moi mau MPU 20 ms */
                if (totalG > 1.05f && step_state == 0 &&
                    (uint32_t)(HAL_GetTick() - last_step_tick) > 220U)
                {
                    step_state = 1;
                    step_count++;
                    last_step_tick = HAL_GetTick();
                    distance += STEP_LENGTH_M;
                    speed_step_bins[speed_bin_index]++;
                }
                else if (totalG < 0.98f)
                {
                    step_state = 0;
                }
            }
        }

        /* ==========================================
           3. CHU KY BME280 / RTC / OLED 500 ms
           ========================================== */
        if ((uint32_t)(HAL_GetTick() - lastTick) >= 500U)
        {
            lastTick = HAL_GetTick();

            /* --------------------------------------
               3.1 DOC BME280
               -------------------------------------- */
            BME280_Read(
                &hi2c1,
                (float *)&temperature,
                (float *)&humidity,
                (float *)&pressure
            );

            /* --------------------------------------
               3.4 KET THUC CANH BAO SAU 30 GIAY
               -------------------------------------- */
            if (fall_latched &&
                (uint32_t)(HAL_GetTick() - fall_display_tick) >=
                FALL_DISPLAY_MS)
            {
                fall_latched = 0;
                isFall = 0;
                shockDetected = 0;

                accident_location_valid = 0;
            }

            /* --------------------------------------
               3.5 CAP NHAT RTC
               -------------------------------------- */
            /* --------------------------------------
   3.5 CAP NHAT RTC
   -------------------------------------- */

/* Doc gio truoc */
if (HAL_RTC_GetTime(
        &hrtc,
        &sTime,
        RTC_FORMAT_BIN) == HAL_OK)
{
    /* Doc ngay sau khi doc gio */
    if (HAL_RTC_GetDate(
            &hrtc,
            &sDate,
            RTC_FORMAT_BIN) == HAL_OK)
    {
        /* Cap nhat chuoi gio */
        snprintf(
            time_str,
            sizeof(time_str),
            "%02d:%02d:%02d",
            sTime.Hours,
            sTime.Minutes,
            sTime.Seconds
        );

        /* Cap nhat chuoi ngay */
        snprintf(
            date_str,
            sizeof(date_str),
            "%02d/%02d/20%02d",
            sDate.Date,
            sDate.Month,
            sDate.Year
        );
    }
}

            /* --------------------------------------
               3.6 DEM BUOC VA TINH TOAN THE THAO
               -------------------------------------- */
            /*
             * Chia thoi gian thanh cac o 1 giay. Moi o luu so buoc
             * trong giay do; 10 o tao thanh cua so truot 10 giay.
             */
            {
                uint32_t now_speed = HAL_GetTick();

                while ((uint32_t)(now_speed - speed_bin_tick) >= 1000U)
                {
                    speed_bin_index++;
                    if (speed_bin_index >= SPEED_WINDOW_SEC)
                    {
                        speed_bin_index = 0;
                    }

                    speed_step_bins[speed_bin_index] = 0;
                    speed_bin_tick += 1000U;

                    if (speed_valid_seconds < SPEED_WINDOW_SEC)
                    {
                        speed_valid_seconds++;
                    }
                }
            }

            calories = step_count * 0.04f;

            /* GPS la nguon toc do uu tien khi co fix hop le. */
            if (gps_fixed)
            {
                speed = gps_speed;
            }
            else if (speed_valid_seconds >= SPEED_WINDOW_SEC)
            {
                uint32_t steps_10s = 0;
                uint8_t i;

                for (i = 0; i < SPEED_WINDOW_SEC; i++)
                {
                    steps_10s += speed_step_bins[i];
                }

                /* km/h = (buoc * m/buoc / 10 giay) * 3,6 */
                speed = ((float)steps_10s * STEP_LENGTH_M * 3.6f) / 10.0f;

                if (speed > 25.0f)
                {
                    speed = 25.0f;
                }
            }
            else
            {
                /* Cho du 10 giay du lieu de toc do fallback on dinh. */
                speed = 0.0f;
            }

            /* --------------------------------------
               3.7 HIEN THI OLED
               Chi thuc hien neu OLED khoi tao OK
               -------------------------------------- */
            if (oled_ok)
            {
                SSD1306_Fill(SSD1306_COLOR_BLACK);

                if (fall_latched)
                {
                    SSD1306_DrawRectangle(
                        0, 0, 127, 63,
                        SSD1306_COLOR_WHITE
                    );

                    SSD1306_GotoXY(18, 10);
                    SSD1306_Puts(
                        "!!! WARNING !!!",
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );

                    SSD1306_GotoXY(14, 28);
                    SSD1306_Puts(
                        "FALL DETECTED!",
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );

                    SSD1306_GotoXY(22, 46);
                    SSD1306_Puts(
                        "MONITORING...",
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );
                }
                else
                {
                    /*
                     * Hien thi nhiet do bang so nguyen de tranh
                     * keo thu vien printf ho tro float vao Flash.
                     */
                    {
                        int temp10 = (int)(temperature * 10.0f);
                        int temp_abs = (temp10 < 0) ? -temp10 : temp10;

                        snprintf(
                            oled_buf,
                            sizeof(oled_buf),
                            "%s%d.%dC %d%%",
                            (temp10 < 0) ? "-" : "",
                            temp_abs / 10,
                            temp_abs % 10,
                            (int)humidity
                        );
                    }

                    SSD1306_GotoXY(2, 0);
                    SSD1306_Puts(
                        oled_buf,
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );

                    Draw_WiFi_Icon(
                        114, 1,
                        SSD1306_COLOR_WHITE
                    );

                    SSD1306_GotoXY(28, 13);
                    SSD1306_Puts(
                        date_str,
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );

                    SSD1306_GotoXY(32, 26);
                    SSD1306_Puts(
                        time_str,
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );

                    SSD1306_DrawLine(
                        2, 38, 125, 38,
                        SSD1306_COLOR_WHITE
                    );

                    {
                        int speed10 = (int)(speed * 10.0f);
                        int cal10 = (int)(calories * 10.0f);

                        snprintf(
                            oled_buf,
                            sizeof(oled_buf),
                            "Spd:%d.%d Cal:%d.%d",
                            speed10 / 10,
                            abs(speed10 % 10),
                            cal10 / 10,
                            abs(cal10 % 10)
                        );
                    }

                    SSD1306_GotoXY(2, 42);
                    SSD1306_Puts(
                        oled_buf,
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );

                    if (distance >= 1000.0f)
                    {
                        uint32_t km100 = (uint32_t)(distance / 10.0f);

                        snprintf(
                            oled_buf,
                            sizeof(oled_buf),
                            "Dist: %lu.%02lukm",
                            (unsigned long)(km100 / 100U),
                            (unsigned long)(km100 % 100U)
                        );
                    }
                    else
                    {
                        uint32_t dist10 = (uint32_t)(distance * 10.0f);

                        snprintf(
                            oled_buf,
                            sizeof(oled_buf),
                            "Dist: %lu.%1lum",
                            (unsigned long)(dist10 / 10U),
                            (unsigned long)(dist10 % 10U)
                        );
                    }

                    SSD1306_GotoXY(2, 53);
                    SSD1306_Puts(
                        oled_buf,
                        &Font_7x10,
                        SSD1306_COLOR_WHITE
                    );
                }

                SSD1306_UpdateScreen();
            }
        }
    }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSE |
        RCC_OSCILLATORTYPE_LSE;

    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.LSEState = RCC_LSE_ON;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;

    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct,
                            FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }

    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_RTC;
    PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;

    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* USER CODE END 6 */
}
#endif
