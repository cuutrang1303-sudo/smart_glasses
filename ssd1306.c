/**
 * original author:    Tilen Majerle<tilen@majerle.eu>
 * modification for STM32f10x & Adafruit Init Sequence
    ----------------------------------------------------------------------
*/
#include "ssd1306.h"
#include "i2c.h"

/* Tr? riêng cho I2C2 trên chân PB10/PB11 */
extern I2C_HandleTypeDef hi2c2;
#define SSD1306_I2C &hi2c2

/* Write command */
#define SSD1306_WRITECOMMAND(command)     ssd1306_I2C_Write(SSD1306_I2C_ADDR, 0x00, (command))
/* Write data */
#define SSD1306_WRITEDATA(data)             ssd1306_I2C_Write(SSD1306_I2C_ADDR, 0x40, (data))
/* Absolute value */
#define ABS(x)   ((x) > 0 ? (x) : -(x))

/* SSD1306 data buffer */
static uint8_t SSD1306_Buffer[SSD1306_WIDTH * SSD1306_HEIGHT / 8];

/* Private SSD1306 structure */
typedef struct {
	uint16_t CurrentX;
	uint16_t CurrentY;
	uint8_t Inverted;
	uint8_t Initialized;
} SSD1306_t;

/* Private variable */
static SSD1306_t SSD1306;

uint8_t SSD1306_Init(void) {

    // I2C2 dã du?c kh?i t?o trong main.c
    // Không g?i MX_I2C2_Init() thêm l?n n?a.

    if (HAL_I2C_IsDeviceReady(SSD1306_I2C,
                              SSD1306_I2C_ADDR,
                              1,
                              20000) != HAL_OK) {
        return 0;
    }

    HAL_Delay(100);

    // Giu nguyen chuoi lenh khoi tao SSD1306 hien tai
	
	/* Chu?i l?nh kh?i t?o chu?n c?a Adafruit SSD1306 128x64 */
	SSD1306_WRITECOMMAND(0xAE); // Display Off
	SSD1306_WRITECOMMAND(0xD5); // Set Display Clock Divide Ratio / Oscillator Frequency
	SSD1306_WRITECOMMAND(0x80); 
	SSD1306_WRITECOMMAND(0xA8); // Set Multiplex Ratio
	SSD1306_WRITECOMMAND(0x3F); // 64 duty
	SSD1306_WRITECOMMAND(0xD3); // Set Display Offset
	SSD1306_WRITECOMMAND(0x00); 
	SSD1306_WRITECOMMAND(0x40); // Set Display Start Line
	SSD1306_WRITECOMMAND(0x8D); // Charge Pump Setting (B?t ngu?n n?i b?)
	SSD1306_WRITECOMMAND(0x14); // Enable Charge Pump
	SSD1306_WRITECOMMAND(0x20); // Set Memory Addressing Mode
	SSD1306_WRITECOMMAND(0x00); // Horizontal Addressing Mode
	SSD1306_WRITECOMMAND(0xA1); // Set Segment Re-map
	SSD1306_WRITECOMMAND(0xC8); // Set COM Output Scan Direction
	SSD1306_WRITECOMMAND(0xDA); // Set COM Pins Hardware Configuration
	SSD1306_WRITECOMMAND(0x12);
	SSD1306_WRITECOMMAND(0x81); // Set Contrast Control
	SSD1306_WRITECOMMAND(0xCF);
	SSD1306_WRITECOMMAND(0xD9); // Set Pre-Charge Period
	SSD1306_WRITECOMMAND(0xF1);
	SSD1306_WRITECOMMAND(0xDB); // Set VCOMH Deselect Level
	SSD1306_WRITECOMMAND(0x40);
	SSD1306_WRITECOMMAND(0xA4); // Entire Display On (Resume)
	SSD1306_WRITECOMMAND(0xA6); // Set Normal Display
	SSD1306_WRITECOMMAND(0xAF); // Display On

	/* Clear screen */
	SSD1306_Fill(SSD1306_COLOR_BLACK);
	SSD1306_UpdateScreen();
	
	/* Set default values */
	SSD1306.CurrentX = 0;
	SSD1306.CurrentY = 0;
	SSD1306.Initialized = 1;
	
	return 1;
}

void SSD1306_UpdateScreen(void) {
	uint8_t m;
	for (m = 0; m < 8; m++) {
		SSD1306_WRITECOMMAND(0xB0 + m);
		SSD1306_WRITECOMMAND(0x00);
		SSD1306_WRITECOMMAND(0x10);
		
		/* Write multi data */
		ssd1306_I2C_WriteMulti(SSD1306_I2C_ADDR, 0x40, &SSD1306_Buffer[SSD1306_WIDTH * m], SSD1306_WIDTH);
	}
}

void SSD1306_ToggleInvert(void) {
	uint16_t i;
	SSD1306.Inverted = !SSD1306.Inverted;
	for (i = 0; i < sizeof(SSD1306_Buffer); i++) {
		SSD1306_Buffer[i] = ~SSD1306_Buffer[i];
	}
}

void SSD1306_Fill(SSD1306_COLOR_t color) {
	memset(SSD1306_Buffer, (color == SSD1306_COLOR_BLACK) ? 0x00 : 0xFF, sizeof(SSD1306_Buffer));
}

void SSD1306_DrawPixel(uint16_t x, uint16_t y, SSD1306_COLOR_t color) {
	if (x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT) {
		return;
	}
	if (SSD1306.Inverted) {
		color = (SSD1306_COLOR_t)!color;
	}
	if (color == SSD1306_COLOR_WHITE) {
		SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] |= 1 << (y % 8);
	} else {
		SSD1306_Buffer[x + (y / 8) * SSD1306_WIDTH] &= ~(1 << (y % 8));
	}
}

void SSD1306_GotoXY(uint16_t x, uint16_t y) {
	SSD1306.CurrentX = x;
	SSD1306.CurrentY = y;
}

char SSD1306_Putc(char ch, FontDef_t* Font, SSD1306_COLOR_t color) {
	uint32_t i, b, j;
	if (SSD1306_WIDTH <= (SSD1306.CurrentX + Font->FontWidth) ||
		SSD1306_HEIGHT <= (SSD1306.CurrentY + Font->FontHeight)) {
		return 0;
	}
	
	for (i = 0; i < Font->FontHeight; i++) {
		b = Font->data[(ch - 32) * Font->FontHeight + i];
		for (j = 0; j < Font->FontWidth; j++) {
			if ((b << j) & 0x8000) {
				SSD1306_DrawPixel(SSD1306.CurrentX + j, (SSD1306.CurrentY + i), (SSD1306_COLOR_t) color);
			} else {
				SSD1306_DrawPixel(SSD1306.CurrentX + j, (SSD1306.CurrentY + i), (SSD1306_COLOR_t)!color);
			}
		}
	}
	SSD1306.CurrentX += Font->FontWidth;
	return ch;
}

char SSD1306_Puts(char* str, FontDef_t* Font, SSD1306_COLOR_t color) {
	while (*str) {
		if (SSD1306_Putc(*str, Font, color) != *str) {
			return *str;
		}
		str++;
	}
	return *str;
}

void SSD1306_DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, SSD1306_COLOR_t c) {
	int16_t dx, dy, sx, sy, err, e2, i, tmp; 
	if (x0 >= SSD1306_WIDTH) x0 = SSD1306_WIDTH - 1;
	if (x1 >= SSD1306_WIDTH) x1 = SSD1306_WIDTH - 1;
	if (y0 >= SSD1306_HEIGHT) y0 = SSD1306_HEIGHT - 1;
	if (y1 >= SSD1306_HEIGHT) y1 = SSD1306_HEIGHT - 1;
	
	dx = (x0 < x1) ? (x1 - x0) : (x0 - x1); 
	dy = (y0 < y1) ? (y1 - y0) : (y0 - y1); 
	sx = (x0 < x1) ? 1 : -1; 
	sy = (y0 < y1) ? 1 : -1; 
	err = ((dx > dy) ? dx : -dy) / 2; 

	if (dx == 0) {
		if (y1 < y0) { tmp = y1; y1 = y0; y0 = tmp; }
		if (x1 < x0) { tmp = x1; x1 = x0; x0 = tmp; }
		for (i = y0; i <= y1; i++) { SSD1306_DrawPixel(x0, i, c); }
		return;
	}
	if (dy == 0) {
		if (y1 < y0) { tmp = y1; y1 = y0; y0 = tmp; }
		if (x1 < x0) { tmp = x1; x1 = x0; x0 = tmp; }
		for (i = x0; i <= x1; i++) { SSD1306_DrawPixel(i, y0, c); }
		return;
	}
	while (1) {
		SSD1306_DrawPixel(x0, y0, c);
		if (x0 == x1 && y0 == y1) break;
		e2 = err; 
		if (e2 > -dx) { err -= dy; x0 += sx; } 
		if (e2 < dy) { err += dx; y0 += sy; } 
	}
}

void SSD1306_DrawRectangle(uint16_t x, uint16_t y, uint16_t w, uint16_t h, SSD1306_COLOR_t c) {
	if (x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT) return;
	if ((x + w) >= SSD1306_WIDTH) w = SSD1306_WIDTH - x;
	if ((y + h) >= SSD1306_HEIGHT) h = SSD1306_HEIGHT - y;
	
	SSD1306_DrawLine(x, y, x + w, y, c);         
	SSD1306_DrawLine(x, y + h, x + w, y + h, c); 
	SSD1306_DrawLine(x, y, x, y + h, c);         
	SSD1306_DrawLine(x + w, y, x + w, y + h, c); 
}

void SSD1306_DrawFilledRectangle(uint16_t x, uint16_t y, uint16_t w, uint16_t h, SSD1306_COLOR_t c) {
	uint8_t i;
	if (x >= SSD1306_WIDTH || y >= SSD1306_HEIGHT) return;
	if ((x + w) >= SSD1306_WIDTH) w = SSD1306_WIDTH - x;
	if ((y + h) >= SSD1306_HEIGHT) h = SSD1306_HEIGHT - y;
	
	for (i = 0; i <= h; i++) {
		SSD1306_DrawLine(x, y + i, x + w, y + i, c);
	}
}

void SSD1306_Clear (void) {
	SSD1306_Fill (0);
    SSD1306_UpdateScreen();
}

void SSD1306_ON(void) {
	SSD1306_WRITECOMMAND(0x8D);  
	SSD1306_WRITECOMMAND(0x14);  
	SSD1306_WRITECOMMAND(0xAF);  
}

void SSD1306_OFF(void) {
	SSD1306_WRITECOMMAND(0x8D);  
	SSD1306_WRITECOMMAND(0x10);
	SSD1306_WRITECOMMAND(0xAE);  
}

void ssd1306_I2C_Init() {
    MX_I2C2_Init();
}

void ssd1306_I2C_WriteMulti(uint8_t address, uint8_t reg, uint8_t* data, uint16_t count) {
    uint8_t dt[256];
    dt[0] = reg;
    uint8_t i;
    for(i = 0; i < count; i++)
        dt[i+1] = data[i];
    HAL_I2C_Master_Transmit(SSD1306_I2C, address, dt, count+1, 100);
}

void ssd1306_I2C_Write(uint8_t address, uint8_t reg, uint8_t data) {
	uint8_t dt[2];
	dt[0] = reg;
	dt[1] = data;
	HAL_I2C_Master_Transmit(SSD1306_I2C, address, dt, 2, 10);
}