/*
 * OLED Display Header File
 * SSD1306 128x64 OLED Display Driver
 */

#ifndef __OLED_DISPLAY_H
#define __OLED_DISPLAY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* OLED Configuration */
#define OLED_WIDTH          128
#define OLED_HEIGHT         64
#define OLED_PAGES          8
#define OLED_I2C_ADDR       0x78    /* 0x3C << 1 */

/* OLED Commands */
#define OLED_CMD_DISPLAY_OFF        0xAE
#define OLED_CMD_DISPLAY_ON         0xAF
#define OLED_CMD_SET_DISPLAY_CLK    0xD5
#define OLED_CMD_SET_MUX_RATIO      0xA8
#define OLED_CMD_SET_DISPLAY_OFFSET 0xD3
#define OLED_CMD_SET_START_LINE     0x40
#define OLED_CMD_CHARGE_PUMP        0x8D
#define OLED_CMD_MEMORY_ADDR_MODE   0x20
#define OLED_CMD_SEGMENT_REMAP      0xA1
#define OLED_CMD_COM_SCAN_DIR       0xC8
#define OLED_CMD_SET_COM_PINS       0xDA
#define OLED_CMD_SET_CONTRAST       0x81
#define OLED_CMD_SET_PRECHARGE      0xD9
#define OLED_CMD_SET_VCOM_DETECT    0xDB
#define OLED_CMD_DISPLAY_ALL_ON_RESUME 0xA4
#define OLED_CMD_NORMAL_DISPLAY     0xA6
#define OLED_CMD_SET_COLUMN_ADDR    0x21
#define OLED_CMD_SET_PAGE_ADDR      0x22

/* Function Prototypes */
void OLED_Init(void);
void OLED_WriteCommand(uint8_t cmd);
void OLED_WriteData(uint8_t data);
void OLED_Clear(void);
void OLED_ClearPage(uint8_t page);
void OLED_SetCursor(uint8_t x, uint8_t y);
void OLED_Refresh(void);
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color);
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t color);
void OLED_DrawRect(uint8_t x, uint8_t y, uint8_t width, uint8_t height, uint8_t color);
void OLED_DrawCircle(uint8_t x0, uint8_t y0, uint8_t r, uint8_t color);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode);
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *str, uint8_t size);
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t len, uint8_t size);
void OLED_DrawBitmap(uint8_t x, uint8_t y, const uint8_t *bitmap, uint8_t width, uint8_t height);
void OLED_SetContrast(uint8_t contrast);
void OLED_DisplayOn(void);
void OLED_DisplayOff(void);
void OLED_InvertDisplay(bool invert);
void OLED_ScrollRight(uint8_t start_page, uint8_t end_page);
void OLED_ScrollLeft(uint8_t start_page, uint8_t end_page);
void OLED_StopScroll(void);

#ifdef __cplusplus
}
#endif

#endif /* __OLED_DISPLAY_H */
