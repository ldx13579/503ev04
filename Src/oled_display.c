/*
 * OLED Display Implementation
 * SSD1306 128x64 OLED Display Driver
 */

#include "oled_display.h"
#include <string.h>
#include <math.h>

/* External I2C Handle */
extern I2C_HandleTypeDef hi2c1;

/* OLED Display Buffer (128x64 = 1024 bytes) */
static uint8_t oled_buffer[OLED_WIDTH * OLED_HEIGHT / 8];

/* Current Cursor Position */
static uint8_t current_x = 0;
static uint8_t current_y = 0;

/* 8x16 Font Table */
const uint8_t F8X16[] = {
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
};

/* 6x12 Font Table (Simplified) */
const uint8_t F6X12[] = {
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
};

/**
 * @brief  Write command to OLED
 * @param  cmd: Command byte
 * @retval None
 */
void OLED_WriteCommand(uint8_t cmd)
{
    uint8_t data[2] = {0x00, cmd};
    HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, data, 2, 1000);
}

/**
 * @brief  Write data to OLED
 * @param  data: Data byte
 * @retval None
 */
void OLED_WriteData(uint8_t data)
{
    uint8_t buf[2] = {0x40, data};
    HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, buf, 2, 1000);
}

/**
 * @brief  Initialize SSD1306 OLED display
 * @retval None
 */
void OLED_Init(void)
{
    HAL_Delay(100);
    
    /* Initialization sequence for SSD1306 */
    OLED_WriteCommand(OLED_CMD_DISPLAY_OFF);
    OLED_WriteCommand(OLED_CMD_SET_DISPLAY_CLK);
    OLED_WriteCommand(0x80);
    OLED_WriteCommand(OLED_CMD_SET_MUX_RATIO);
    OLED_WriteCommand(0x3F);
    OLED_WriteCommand(OLED_CMD_SET_DISPLAY_OFFSET);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(OLED_CMD_SET_START_LINE | 0x00);
    OLED_WriteCommand(OLED_CMD_CHARGE_PUMP);
    OLED_WriteCommand(0x14);
    OLED_WriteCommand(OLED_CMD_MEMORY_ADDR_MODE);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(OLED_CMD_SEGMENT_REMAP);
    OLED_WriteCommand(OLED_CMD_COM_SCAN_DIR);
    OLED_WriteCommand(OLED_CMD_SET_COM_PINS);
    OLED_WriteCommand(0x12);
    OLED_WriteCommand(OLED_CMD_SET_CONTRAST);
    OLED_WriteCommand(0xCF);
    OLED_WriteCommand(OLED_CMD_SET_PRECHARGE);
    OLED_WriteCommand(0xF1);
    OLED_WriteCommand(OLED_CMD_SET_VCOM_DETECT);
    OLED_WriteCommand(0x40);
    OLED_WriteCommand(OLED_CMD_DISPLAY_ALL_ON_RESUME);
    OLED_WriteCommand(OLED_CMD_NORMAL_DISPLAY);
    OLED_WriteCommand(OLED_CMD_DISPLAY_ON);
    
    /* Clear display buffer */
    OLED_Clear();
    OLED_Refresh();
    
    /* Reset cursor */
    current_x = 0;
    current_y = 0;
}

/**
 * @brief  Clear entire display buffer
 * @retval None
 */
void OLED_Clear(void)
{
    memset(oled_buffer, 0x00, sizeof(oled_buffer));
}

/**
 * @brief  Clear a specific page
 * @param  page: Page number (0-7)
 * @retval None
 */
void OLED_ClearPage(uint8_t page)
{
    if (page < OLED_PAGES)
    {
        memset(&oled_buffer[page * OLED_WIDTH], 0x00, OLED_WIDTH);
    }
}

/**
 * @brief  Set cursor position
 * @param  x: Column (0-127)
 * @param  y: Page (0-7)
 * @retval None
 */
void OLED_SetCursor(uint8_t x, uint8_t y)
{
    if (x < OLED_WIDTH && y < OLED_PAGES)
    {
        current_x = x;
        current_y = y;
    }
}

/**
 * @brief  Refresh display (send buffer to OLED)
 * @retval None
 */
void OLED_Refresh(void)
{
    uint8_t i;
    uint8_t page_buffer[OLED_WIDTH + 1];
    
    for (i = 0; i < OLED_PAGES; i++)
    {
        /* Set page and column address */
        OLED_WriteCommand(OLED_CMD_SET_PAGE_ADDR);
        OLED_WriteCommand(i);
        OLED_WriteCommand(i);
        OLED_WriteCommand(OLED_CMD_SET_COLUMN_ADDR);
        OLED_WriteCommand(0);
        OLED_WriteCommand(OLED_WIDTH - 1);
        
        /* Prepare buffer with data command prefix */
        page_buffer[0] = 0x40;
        memcpy(&page_buffer[1], &oled_buffer[i * OLED_WIDTH], OLED_WIDTH);
        
        /* Send page data */
        HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, page_buffer, OLED_WIDTH + 1, 1000);
    }
}

/**
 * @brief  Draw a single pixel in buffer
 * @param  x: X coordinate
 * @param  y: Y coordinate
 * @param  color: 1 for set, 0 for clear
 * @retval None
 */
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT)
    {
        return;
    }
    
    if (color)
    {
        oled_buffer[x + (y / 8) * OLED_WIDTH] |= 1 << (y % 8);
    }
    else
    {
        oled_buffer[x + (y / 8) * OLED_WIDTH] &= ~(1 << (y % 8));
    }
}

/**
 * @brief  Draw a line using Bresenham's algorithm
 * @param  x1, y1: Start point
 * @param  x2, y2: End point
 * @param  color: Pixel color
 * @retval None
 */
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t color)
{
    int16_t dx = abs(x2 - x1);
    int16_t dy = abs(y2 - y1);
    int16_t sx = (x1 < x2) ? 1 : -1;
    int16_t sy = (y1 < y2) ? 1 : -1;
    int16_t err = dx - dy;
    int16_t e2;
    
    while (1)
    {
        OLED_DrawPixel(x1, y1, color);
        
        if (x1 == x2 && y1 == y2) break;
        
        e2 = 2 * err;
        if (e2 > -dy)
        {
            err -= dy;
            x1 += sx;
        }
        if (e2 < dx)
        {
            err += dx;
            y1 += sy;
        }
    }
}

/**
 * @brief  Draw a rectangle
 * @param  x, y: Top-left corner
 * @param  width, height: Rectangle dimensions
 * @param  color: Pixel color
 * @retval None
 */
void OLED_DrawRect(uint8_t x, uint8_t y, uint8_t width, uint8_t height, uint8_t color)
{
    OLED_DrawLine(x, y, x + width, y, color);
    OLED_DrawLine(x, y + height, x + width, y + height, color);
    OLED_DrawLine(x, y, x, y + height, color);
    OLED_DrawLine(x + width, y, x + width, y + height, color);
}

/**
 * @brief  Draw a circle
 * @param  x0, y0: Center coordinates
 * @param  r: Radius
 * @param  color: Pixel color
 * @retval None
 */
void OLED_DrawCircle(uint8_t x0, uint8_t y0, uint8_t r, uint8_t color)
{
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;
    
    OLED_DrawPixel(x0, y0 + r, color);
    OLED_DrawPixel(x0, y0 - r, color);
    OLED_DrawPixel(x0 + r, y0, color);
    OLED_DrawPixel(x0 - r, y0, color);
    
    while (x < y)
    {
        if (f >= 0)
        {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;
        
        OLED_DrawPixel(x0 + x, y0 + y, color);
        OLED_DrawPixel(x0 - x, y0 + y, color);
        OLED_DrawPixel(x0 + x, y0 - y, color);
        OLED_DrawPixel(x0 - x, y0 - y, color);
        OLED_DrawPixel(x0 + y, y0 + x, color);
        OLED_DrawPixel(x0 - y, y0 + x, color);
        OLED_DrawPixel(x0 + y, y0 - x, color);
        OLED_DrawPixel(x0 - y, y0 - x, color);
    }
}

/**
 * @brief  Display a single character
 * @param  x: X position
 * @param  y: Y position (page)
 * @param  chr: Character to display
 * @param  size: Font size (12 or 16)
 * @param  mode: Display mode (1=normal, 0=inverted)
 * @retval None
 */
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode)
{
    uint8_t c = chr - ' ';
    uint8_t i, j;
    uint8_t temp;
    
    if (x > OLED_WIDTH - size / 2)
    {
        x = 0;
        y++;
    }
    
    if (y > OLED_PAGES - 1)
    {
        y = 0;
    }
    
    if (size == 16)
    {
        /* 8x16 font */
        for (i = 0; i < 16; i++)
        {
            temp = F8X16[c * 16 + i];
            for (j = 0; j < 8; j++)
            {
                if (temp & 0x80)
                {
                    if (mode == 1)
                    {
                        OLED_DrawPixel(x + j, y * 8 + i, 1);
                    }
                    else
                    {
                        OLED_DrawPixel(x + j, y * 8 + i, 0);
                    }
                }
                else
                {
                    if (mode == 1)
                    {
                        OLED_DrawPixel(x + j, y * 8 + i, 0);
                    }
                    else
                    {
                        OLED_DrawPixel(x + j, y * 8 + i, 1);
                    }
                }
                temp <<= 1;
            }
        }
        current_x += 8;
    }
    else if (size == 12)
    {
        /* 6x12 font (simplified) */
        current_x += 6;
    }
}

/**
 * @brief  Display a string
 * @param  x: X position
 * @param  y: Y position (page)
 * @param  str: String pointer
 * @param  size: Font size
 * @retval None
 */
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *str, uint8_t size)
{
    uint8_t j = 0;
    
    OLED_SetCursor(x, y);
    
    while (str[j] != '\0')
    {
        OLED_ShowChar(current_x, current_y, str[j], size, 1);
        
        if (size == 16)
        {
            current_x += 8;
        }
        else
        {
            current_x += 6;
        }
        
        /* Wrap to next line if needed */
        if (current_x > OLED_WIDTH - 1)
        {
            current_x = 0;
            current_y += (size == 16) ? 2 : 1;
        }
        
        j++;
    }
}

/**
 * @brief  Display an integer number
 * @param  x: X position
 * @param  y: Y position (page)
 * @param  num: Number to display
 * @param  len: Length of number (digits)
 * @param  size: Font size
 * @retval None
 */
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size)
{
    uint8_t t, temp;
    uint8_t enshow = 0;
    
    for (t = 0; t < len; t++)
    {
        temp = (num / pow(10, len - t - 1)) % 10;
        
        if (enshow == 0 && t < (len - 1))
        {
            if (temp == 0)
            {
                OLED_ShowChar(x + (size / 2) * t, y, ' ', size, 1);
                continue;
            }
            else
            {
                enshow = 1;
            }
        }
        
        OLED_ShowChar(x + (size / 2) * t, y, temp + '0', size, 1);
    }
}

/**
 * @brief  Display a floating point number
 * @param  x: X position
 * @param  y: Y position (page)
 * @param  num: Number to display
 * @param  len: Total length (including decimal point)
 * @param  size: Font size
 * @retval None
 */
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t len, uint8_t size)
{
    int32_t int_part = (int32_t)num;
    float frac_part = num - int_part;
    uint8_t i = 0;
    uint8_t pos = 0;
    
    /* Display integer part */
    if (int_part < 0)
    {
        OLED_ShowChar(x + pos * (size / 2), y, '-', size, 1);
        pos++;
        int_part = -int_part;
    }
    
    /* Count digits in integer part */
    int32_t temp = int_part;
    uint8_t int_digits = 0;
    do
    {
        int_digits++;
        temp /= 10;
    } while (temp > 0);
    
    /* Display integer digits */
    for (i = 0; i < int_digits; i++)
    {
        uint8_t digit = (int_part / (uint32_t)pow(10, int_digits - 1 - i)) % 10;
        OLED_ShowChar(x + pos * (size / 2), y, digit + '0', size, 1);
        pos++;
    }
    
    /* Display decimal point */
    OLED_ShowChar(x + pos * (size / 2), y, '.', size, 1);
    pos++;
    
    /* Display fractional part (2 digits) */
    for (i = 0; i < 2 && pos < len; i++)
    {
        frac_part *= 10;
        uint8_t digit = (uint8_t)frac_part;
        OLED_ShowChar(x + pos * (size / 2), y, digit + '0', size, 1);
        frac_part -= digit;
        pos++;
    }
}

/**
 * @brief  Draw a bitmap image
 * @param  x, y: Top-left position
 * @param  bitmap: Pointer to bitmap data
 * @param  width, height: Bitmap dimensions
 * @retval None
 */
void OLED_DrawBitmap(uint8_t x, uint8_t y, const uint8_t *bitmap, uint8_t width, uint8_t height)
{
    uint16_t i, j;
    uint8_t pages = (height + 7) / 8;
    
    for (j = 0; j < pages; j++)
    {
        for (i = 0; i < width; i++)
        {
            if (x + i < OLED_WIDTH && y + j < OLED_PAGES)
            {
                oled_buffer[(y + j) * OLED_WIDTH + (x + i)] = bitmap[j * width + i];
            }
        }
    }
}

/**
 * @brief  Set display contrast
 * @param  contrast: Contrast value (0-255)
 * @retval None
 */
void OLED_SetContrast(uint8_t contrast)
{
    OLED_WriteCommand(OLED_CMD_SET_CONTRAST);
    OLED_WriteCommand(contrast);
}

/**
 * @brief  Turn display on
 * @retval None
 */
void OLED_DisplayOn(void)
{
    OLED_WriteCommand(OLED_CMD_DISPLAY_ON);
}

/**
 * @brief  Turn display off
 * @retval None
 */
void OLED_DisplayOff(void)
{
    OLED_WriteCommand(OLED_CMD_DISPLAY_OFF);
}

/**
 * @brief  Invert display
 * @param  invert: true to invert, false for normal
 * @retval None
 */
void OLED_InvertDisplay(bool invert)
{
    if (invert)
    {
        OLED_WriteCommand(0xA7);
    }
    else
    {
        OLED_WriteCommand(OLED_CMD_NORMAL_DISPLAY);
    }
}

/**
 * @brief  Start right scroll
 * @param  start_page: Starting page
 * @param  end_page: Ending page
 * @retval None
 */
void OLED_ScrollRight(uint8_t start_page, uint8_t end_page)
{
    OLED_WriteCommand(0x26);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(start_page);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(end_page);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(0xFF);
    OLED_WriteCommand(0x2F);
}

/**
 * @brief  Start left scroll
 * @param  start_page: Starting page
 * @param  end_page: Ending page
 * @retval None
 */
void OLED_ScrollLeft(uint8_t start_page, uint8_t end_page)
{
    OLED_WriteCommand(0x27);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(start_page);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(end_page);
    OLED_WriteCommand(0x00);
    OLED_WriteCommand(0xFF);
    OLED_WriteCommand(0x2F);
}

/**
 * @brief  Stop scrolling
 * @retval None
 */
void OLED_StopScroll(void)
{
    OLED_WriteCommand(0x2E);
}
