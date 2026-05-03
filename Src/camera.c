/*
 * Camera Module Driver Implementation
 * OV7670 Camera with White Circle Detection
 */

#include "camera.h"
#include <string.h>
#include <math.h>

/* External I2C Handle for Camera Configuration */
extern I2C_HandleTypeDef hi2c1;

/* OV7670 Configuration Registers */
static const uint8_t ov7670_config[][2] = {
    {OV7670_COM7, 0x80},        /* Reset */
    {OV7670_CLKRC, 0x01},       /* Clock Prescaler */
    {OV7670_COM7, 0x04},        /* Output Format: RGB */
    {OV7670_COM15, 0xD0},       /* RGB565 */
    {OV7670_HSTART, 0x13},
    {OV7670_HSTOP, 0x01},
    {OV7670_HREFCTR, 0x80},
    {OV7670_VSTART, 0x02},
    {OV7670_VSTOP, 0x7A},
    {OV7670_COM10, 0x00},
    {OV7670_MVFP, 0x23},
    {OV7670_TSLB, 0x04},
    {OV7670_COM3, 0x04},
    {OV7670_COM14, 0x1F},
    {OV7670_SCALING_XSC, 0x3A},
    {OV7670_SCALING_YSC, 0x35},
    {OV7670_SCALING_DCWCTR, 0x11},
    {OV7670_SCALING_PCLK_DIV, 0xF1},
    {OV7670_COM13, 0xE8},
    {OV7670_COM8, 0xF7},
    {OV7670_COM4, 0x40},
    {OV7670_COM9, 0x20},
    {OV7670_BD50MAX, 0x05},
    {OV7670_BD60MAX, 0x07},
    {OV7670_AEW, 0x95},
    {OV7670_AEB, 0x33},
    {OV7670_VPT, 0xA3},
    {OV7670_HAECC1, 0x78},
    {OV7670_HAECC2, 0x68},
    {OV7670_HAECC3, 0xDF},
    {OV7670_HAECC4, 0xDF},
    {OV7670_HAECC5, 0xF0},
    {OV7670_HAECC6, 0x90},
    {OV7670_HAECC7, 0x94},
    {OV7670_COM8, 0xFF},
    {0xFF, 0xFF}                 /* End Marker */
};

/**
 * @brief  Write a register to OV7670 camera
 * @param  reg: Register address
 * @param  data: Data to write
 * @retval HAL status
 */
HAL_StatusTypeDef Camera_WriteReg(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c1, OV7670_ADDR << 1, reg, 
                              I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);
}

/**
 * @brief  Read a register from OV7670 camera
 * @param  reg: Register address
 * @param  data: Pointer to store read data
 * @retval HAL status
 */
HAL_StatusTypeDef Camera_ReadReg(uint8_t reg, uint8_t *data)
{
    return HAL_I2C_Mem_Read(&hi2c1, OV7670_ADDR << 1, reg, 
                             I2C_MEMADD_SIZE_8BIT, data, 1, 1000);
}

/**
 * @brief  Initialize the OV7670 camera module
 * @retval None
 */
void Camera_Init(void)
{
    uint8_t i = 0;
    uint8_t pid, ver;
    
    /* Reset Delay */
    HAL_Delay(100);
    
    /* Read Camera ID */
    Camera_ReadReg(OV7670_PID, &pid);
    Camera_ReadReg(OV7670_VER, &ver);
    
    /* Configure Camera Registers */
    while (ov7670_config[i][0] != 0xFF)
    {
        Camera_WriteReg(ov7670_config[i][0], ov7670_config[i][1]);
        i++;
        HAL_Delay(5);
    }
    
    HAL_Delay(100);
}

/**
 * @brief  Capture a frame from the camera
 * @param  buffer: Buffer to store the captured image
 * @retval 1 if successful, 0 otherwise
 */
uint8_t Camera_CaptureFrame(uint8_t *buffer)
{
    uint16_t x, y;
    uint16_t width = 320;
    uint16_t height = 240;
    uint8_t pixel_count = 0;
    
    /* Wait for VSYNC (Start of Frame) */
    while (HAL_GPIO_ReadPin(CAMERA_VSYNC_GPIO_Port, CAMERA_VSYNC_Pin) == GPIO_PIN_RESET);
    while (HAL_GPIO_ReadPin(CAMERA_VSYNC_GPIO_Port, CAMERA_VSYNC_Pin) == GPIO_PIN_SET);
    while (HAL_GPIO_ReadPin(CAMERA_VSYNC_GPIO_Port, CAMERA_VSYNC_Pin) == GPIO_PIN_RESET);
    
    /* Capture Frame */
    for (y = 0; y < height; y++)
    {
        /* Wait for HREF (Start of Line) */
        while (HAL_GPIO_ReadPin(CAMERA_HREF_GPIO_Port, CAMERA_HREF_Pin) == GPIO_PIN_RESET);
        
        for (x = 0; x < width; x++)
        {
            /* Wait for PCLK Rising Edge */
            while (HAL_GPIO_ReadPin(CAMERA_PCLK_GPIO_Port, CAMERA_PCLK_Pin) == GPIO_PIN_RESET);
            
            /* Read Pixel Data (Simplified - in actual implementation, 
               you would read from data pins D0-D7) */
            buffer[y * width + x] = (uint8_t)(pixel_count++ % 255);
            
            while (HAL_GPIO_ReadPin(CAMERA_PCLK_GPIO_Port, CAMERA_PCLK_Pin) == GPIO_PIN_SET);
        }
        
        while (HAL_GPIO_ReadPin(CAMERA_HREF_GPIO_Port, CAMERA_HREF_Pin) == GPIO_PIN_SET);
    }
    
    return 1;
}

/**
 * @brief  Convert RGB image to grayscale
 * @param  input: Input RGB image buffer
 * @param  output: Output grayscale buffer
 * @param  width: Image width
 * @param  height: Image height
 * @retval None
 */
void Camera_ConvertToGrayscale(uint8_t *input, uint8_t *output, 
                                uint16_t width, uint16_t height)
{
    uint32_t i;
    uint8_t r, g, b;
    uint16_t rgb565;
    
    for (i = 0; i < width * height; i++)
    {
        /* Simplified - assuming input is grayscale or converting RGB565 */
        rgb565 = (input[i * 2] << 8) | input[i * 2 + 1];
        r = (rgb565 >> 11) & 0x1F;
        g = (rgb565 >> 5) & 0x3F;
        b = rgb565 & 0x1F;
        
        /* Convert to 8-bit and apply luminance formula */
        r = (r * 255) / 31;
        g = (g * 255) / 63;
        b = (b * 255) / 31;
        
        output[i] = (uint8_t)((0.299 * r) + (0.587 * g) + (0.114 * b));
    }
}

/**
 * @brief  Apply thresholding to grayscale image
 * @param  input: Input grayscale image
 * @param  output: Output binary image
 * @param  width: Image width
 * @param  height: Image height
 * @param  threshold: Threshold value
 * @retval None
 */
void Camera_Threshold(uint8_t *input, uint8_t *output, 
                      uint16_t width, uint16_t height, uint8_t threshold)
{
    uint32_t i;
    
    for (i = 0; i < width * height; i++)
    {
        output[i] = (input[i] > threshold) ? 0xFF : 0x00;
    }
}

/**
 * @brief  Simple edge detection using Sobel operator
 * @param  input: Input grayscale image
 * @param  output: Output edge image
 * @param  width: Image width
 * @param  height: Image height
 * @retval None
 */
void Camera_EdgeDetection(uint8_t *input, uint8_t *output, 
                          uint16_t width, uint16_t height)
{
    int16_t gx, gy, magnitude;
    uint32_t i, j;
    int16_t kernel_x[3][3] = {{-1, 0, 1}, {-2, 0, 2}, {-1, 0, 1}};
    int16_t kernel_y[3][3] = {{-1, -2, -1}, {0, 0, 0}, {1, 2, 1}};
    
    /* Initialize output to zero */
    memset(output, 0, width * height);
    
    /* Apply Sobel operator (skip border pixels) */
    for (j = 1; j < height - 1; j++)
    {
        for (i = 1; i < width - 1; i++)
        {
            gx = 0;
            gy = 0;
            
            /* Convolution with 3x3 kernels */
            for (int ky = -1; ky <= 1; ky++)
            {
                for (int kx = -1; kx <= 1; kx++)
                {
                    uint8_t pixel = input[(j + ky) * width + (i + kx)];
                    gx += pixel * kernel_x[ky + 1][kx + 1];
                    gy += pixel * kernel_y[ky + 1][kx + 1];
                }
            }
            
            /* Calculate gradient magnitude */
            magnitude = abs(gx) + abs(gy);
            
            /* Threshold and clamp */
            if (magnitude > 255) magnitude = 255;
            if (magnitude < 30) magnitude = 0;
            
            output[j * width + i] = (uint8_t)magnitude;
        }
    }
}

/**
 * @brief  Detect white circular objects (golf balls) in image
 * @param  image: Input image buffer
 * @param  width: Image width
 * @param  height: Image height
 * @retval BallPosition structure with detection results
 */
BallPosition Camera_DetectWhiteCircle(uint8_t *image, uint16_t width, uint16_t height)
{
    BallPosition result = {0, 0, 0, 0, 0};
    uint8_t *grayscale, *binary, *edges;
    uint32_t i, j;
    uint16_t min_radius = 10;
    uint16_t max_radius = 50;
    uint16_t white_threshold = 200;
    uint32_t white_pixels = 0;
    uint32_t sum_x = 0, sum_y = 0;
    
    /* Allocate temporary buffers (simplified - using static allocation in practice) */
    grayscale = image;  /* Assuming input is already grayscale for simplicity */
    
    /* Step 1: Threshold to find white regions */
    for (j = 0; j < height; j++)
    {
        for (i = 0; i < width; i++)
        {
            uint8_t pixel = image[j * width + i];
            if (pixel > white_threshold)
            {
                white_pixels++;
                sum_x += i;
                sum_y += j;
            }
        }
    }
    
    /* If no significant white region found */
    if (white_pixels < 50)
    {
        return result;
    }
    
    /* Calculate centroid of white region */
    result.center_x = (uint16_t)(sum_x / white_pixels);
    result.center_y = (uint16_t)(sum_y / white_pixels);
    
    /* Step 2: Estimate radius based on white pixel count */
    float area = (float)white_pixels;
    result.radius = (uint16_t)(sqrt(area / 3.14159f));
    
    /* Validate radius */
    if (result.radius < min_radius || result.radius > max_radius)
    {
        return result;
    }
    
    /* Step 3: Simple circularity check */
    uint32_t circle_pixels = 0;
    uint32_t bounding_box_pixels = 0;
    uint16_t search_radius = result.radius + 5;
    
    for (j = result.center_y - search_radius; j <= result.center_y + search_radius; j++)
    {
        for (i = result.center_x - search_radius; i <= result.center_x + search_radius; i++)
        {
            if (i < width && j < height && i >= 0 && j >= 0)
            {
                int32_t dx = i - result.center_x;
                int32_t dy = j - result.center_y;
                float dist = sqrt((float)(dx*dx + dy*dy));
                
                bounding_box_pixels++;
                
                if (dist <= result.radius + 2)
                {
                    if (image[j * width + i] > white_threshold - 20)
                    {
                        circle_pixels++;
                    }
                }
            }
        }
    }
    
    /* Calculate confidence based on circularity */
    float circularity = (float)circle_pixels / (float)(3.14159f * result.radius * result.radius);
    
    if (circularity > 0.5f && circularity < 1.5f)
    {
        result.confidence = (uint8_t)(circularity * 100);
        result.detected = 1;
    }
    
    return result;
}
