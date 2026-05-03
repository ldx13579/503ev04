/*
 * Smart Ball Caddy Robot - Main Header File
 * STM32F4xx Based System
 */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* System Clock Configuration */
void SystemClock_Config(void);
void Error_Handler(void);

/* GPIO Pin Definitions */
/* Motor Control Pins */
#define MOTOR_A_IN1_Pin GPIO_PIN_0
#define MOTOR_A_IN1_GPIO_Port GPIOA
#define MOTOR_A_IN2_Pin GPIO_PIN_1
#define MOTOR_A_IN2_GPIO_Port GPIOA
#define MOTOR_B_IN1_Pin GPIO_PIN_2
#define MOTOR_B_IN1_GPIO_Port GPIOA
#define MOTOR_B_IN2_Pin GPIO_PIN_3
#define MOTOR_B_IN2_GPIO_Port GPIOA

/* PWM Pins for Motor Speed Control */
#define MOTOR_A_PWM_Pin GPIO_PIN_8
#define MOTOR_A_PWM_GPIO_Port GPIOA
#define MOTOR_B_PWM_Pin GPIO_PIN_9
#define MOTOR_B_PWM_GPIO_Port GPIOA

/* OLED I2C Pins */
#define OLED_SCL_Pin GPIO_PIN_6
#define OLED_SCL_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_7
#define OLED_SDA_GPIO_Port GPIOB

/* Bluetooth UART Pins */
#define BT_TX_Pin GPIO_PIN_2
#define BT_TX_GPIO_Port GPIOA
#define BT_RX_Pin GPIO_PIN_3
#define BT_RX_GPIO_Port GPIOA

/* Weight Sensor Pins (HX711) */
#define HX711_DT_Pin GPIO_PIN_4
#define HX711_DT_GPIO_Port GPIOC
#define HX711_SCK_Pin GPIO_PIN_5
#define HX711_SCK_GPIO_Port GPIOC

/* Camera Module Pins (OV7670) */
#define CAMERA_SCL_Pin GPIO_PIN_8
#define CAMERA_SCL_GPIO_Port GPIOB
#define CAMERA_SDA_Pin GPIO_PIN_9
#define CAMERA_SDA_GPIO_Port GPIOB
#define CAMERA_VSYNC_Pin GPIO_PIN_7
#define CAMERA_VSYNC_GPIO_Port GPIOA
#define CAMERA_HREF_Pin GPIO_PIN_6
#define CAMERA_HREF_GPIO_Port GPIOA
#define CAMERA_PCLK_Pin GPIO_PIN_5
#define CAMERA_PCLK_GPIO_Port GPIOA

/* LED Indicators */
#define LED_STATUS_Pin GPIO_PIN_13
#define LED_STATUS_GPIO_Port GPIOC

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
