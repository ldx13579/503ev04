/*
 * Camera Module Driver Header File
 * OV7670 Camera with White Circle Detection
 */

#ifndef __CAMERA_H
#define __CAMERA_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* OV7670 Camera Register Addresses */
#define OV7670_ADDR          0x21
#define OV7670_GAIN          0x00
#define OV7670_BLUE          0x01
#define OV7670_RED           0x02
#define OV7670_VREF          0x03
#define OV7670_COM1          0x04
#define OV7670_BAVE          0x05
#define OV7670_GEAVE         0x06
#define OV7670_RSVD7         0x07
#define OV7670_COM2          0x09
#define OV7670_PID           0x0A
#define OV7670_VER           0x0B
#define OV7670_COM3          0x0C
#define OV7670_COM4          0x0D
#define OV7670_COM5          0x0E
#define OV7670_COM6          0x0F
#define OV7670_AECH          0x10
#define OV7670_CLKRC         0x11
#define OV7670_COM7          0x12
#define OV7670_COM8          0x13
#define OV7670_COM9          0x14
#define OV7670_COM10         0x15
#define OV7670_HSTART        0x17
#define OV7670_HSTOP         0x18
#define OV7670_VSTART        0x19
#define OV7670_VSTOP         0x1A
#define OV7670_PSHFT         0x1B
#define OV7670_MIDH          0x1C
#define OV7670_MIDL          0x1D
#define OV7670_MVFP          0x1E
#define OV7670_LAEC          0x1F
#define OV7670_ADCCTR0       0x20
#define OV7670_ADCCTR1       0x21
#define OV7670_ADCCTR2       0x22
#define OV7670_ADCCTR3       0x23
#define OV7670_AEW           0x24
#define OV7670_AEB           0x25
#define OV7670_VPT           0x26
#define OV7670_BBIAS         0x27
#define OV7670_GbBIAS        0x28
#define OV7670_RSVD29        0x29
#define OV7670_HREFCTR       0x32
#define OV7670_TSLB          0x3A
#define OV7670_COM11         0x3B
#define OV7670_TGT_B         0x3C
#define OV7670_TGT_R         0x3D
#define OV7670_TGT_Gb        0x3E
#define OV7670_TGT_Gr        0x3F

/* Ball Position Structure */
typedef struct {
    uint16_t center_x;
    uint16_t center_y;
    uint16_t radius;
    uint8_t confidence;
    uint8_t detected;
} BallPosition;

/* Function Prototypes */
void Camera_Init(void);
HAL_StatusTypeDef Camera_WriteReg(uint8_t reg, uint8_t data);
HAL_StatusTypeDef Camera_ReadReg(uint8_t reg, uint8_t *data);
uint8_t Camera_CaptureFrame(uint8_t *buffer);
BallPosition Camera_DetectWhiteCircle(uint8_t *image, uint16_t width, uint16_t height);
void Camera_ConvertToGrayscale(uint8_t *input, uint8_t *output, uint16_t width, uint16_t height);
void Camera_Threshold(uint8_t *input, uint8_t *output, uint16_t width, uint16_t height, uint8_t threshold);
void Camera_EdgeDetection(uint8_t *input, uint8_t *output, uint16_t width, uint16_t height);

#ifdef __cplusplus
}
#endif

#endif /* __CAMERA_H */
