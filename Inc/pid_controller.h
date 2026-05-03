/*
 * PID Controller Header File
 * For Differential Drive Motor Control
 */

#ifndef __PID_CONTROLLER_H
#define __PID_CONTROLLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* PID Controller Structure */
typedef struct {
    float Kp;           /* Proportional Gain */
    float Ki;           /* Integral Gain */
    float Kd;           /* Derivative Gain */
    
    float setpoint;     /* Desired Value */
    float integral;     /* Integral Sum */
    float prev_error;   /* Previous Error */
    float prev_output;  /* Previous Output */
    
    float integral_max; /* Maximum Integral Limit */
    float integral_min; /* Minimum Integral Limit */
    float output_max;   /* Maximum Output Limit */
    float output_min;   /* Minimum Output Limit */
    
    uint32_t last_time; /* Last Update Time (ms) */
} PID_HandleTypeDef;

/* Function Prototypes */
void PID_Init(PID_HandleTypeDef *pid, float Kp, float Ki, float Kd);
void PID_SetGains(PID_HandleTypeDef *pid, float Kp, float Ki, float Kd);
void PID_SetSetpoint(PID_HandleTypeDef *pid, float setpoint);
void PID_SetOutputLimits(PID_HandleTypeDef *pid, float min, float max);
void PID_SetIntegralLimits(PID_HandleTypeDef *pid, float min, float max);
float PID_Compute(PID_HandleTypeDef *pid, float measured_value);
float PID_ComputeError(PID_HandleTypeDef *pid, float error);
void PID_Reset(PID_HandleTypeDef *pid);

#ifdef __cplusplus
}
#endif

#endif /* __PID_CONTROLLER_H */
