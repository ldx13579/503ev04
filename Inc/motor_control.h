/*
 * Motor Control Header File
 * Differential Drive Motor Control with PWM
 */

#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* Motor Direction Definitions */
typedef enum {
    MOTOR_STOP = 0,
    MOTOR_FORWARD,
    MOTOR_BACKWARD,
    MOTOR_BRAKE
} MotorDirection;

/* Motor Speed Limits */
#define MOTOR_MAX_SPEED        100.0f
#define MOTOR_MIN_SPEED        0.0f
#define MOTOR_PWM_MAX          999    /* Matches TIM1 ARR value */

/* Function Prototypes */
void Motor_Init(void);
void Motor_SetSpeed(float speed_a, float speed_b);
void Motor_SetDirection(MotorDirection dir_a, MotorDirection dir_b);
void Motor_Stop(void);
void Motor_Brake(void);
void Motor_MoveForward(float speed);
void Motor_MoveBackward(float speed);
void Motor_TurnLeft(float speed);
void Motor_TurnRight(float speed);
void Motor_SpinLeft(float speed);
void Motor_SpinRight(float speed);
void Motor_SetPWM(uint8_t channel, uint16_t pulse);
void Motor_EncoderInit(void);
int32_t Motor_GetEncoderA(void);
int32_t Motor_GetEncoderB(void);
void Motor_ResetEncoders(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_CONTROL_H */
