/*
 * PID Controller Implementation
 * For Differential Drive Motor Control
 */

#include "pid_controller.h"

/**
 * @brief  Initialize PID controller with default parameters
 * @param  pid: Pointer to PID handle structure
 * @param  Kp: Proportional gain
 * @param  Ki: Integral gain
 * @param  Kd: Derivative gain
 * @retval None
 */
void PID_Init(PID_HandleTypeDef *pid, float Kp, float Ki, float Kd)
{
    /* Set PID gains */
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    
    /* Initialize state variables */
    pid->setpoint = 0.0f;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_output = 0.0f;
    
    /* Set default limits */
    pid->integral_max = 100.0f;
    pid->integral_min = -100.0f;
    pid->output_max = 100.0f;
    pid->output_min = -100.0f;
    
    /* Initialize time */
    pid->last_time = HAL_GetTick();
}

/**
 * @brief  Update PID controller gains
 * @param  pid: Pointer to PID handle structure
 * @param  Kp: New proportional gain
 * @param  Ki: New integral gain
 * @param  Kd: New derivative gain
 * @retval None
 */
void PID_SetGains(PID_HandleTypeDef *pid, float Kp, float Ki, float Kd)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

/**
 * @brief  Set the desired setpoint for PID controller
 * @param  pid: Pointer to PID handle structure
 * @param  setpoint: Desired target value
 * @retval None
 */
void PID_SetSetpoint(PID_HandleTypeDef *pid, float setpoint)
{
    pid->setpoint = setpoint;
}

/**
 * @brief  Set output limits for PID controller
 * @param  pid: Pointer to PID handle structure
 * @param  min: Minimum output value
 * @param  max: Maximum output value
 * @retval None
 */
void PID_SetOutputLimits(PID_HandleTypeDef *pid, float min, float max)
{
    if (min < max)
    {
        pid->output_min = min;
        pid->output_max = max;
    }
}

/**
 * @brief  Set integral limits to prevent windup
 * @param  pid: Pointer to PID handle structure
 * @param  min: Minimum integral value
 * @param  max: Maximum integral value
 * @retval None
 */
void PID_SetIntegralLimits(PID_HandleTypeDef *pid, float min, float max)
{
    if (min < max)
    {
        pid->integral_min = min;
        pid->integral_max = max;
    }
}

/**
 * @brief  Compute PID output based on measured value
 * @param  pid: Pointer to PID handle structure
 * @param  measured_value: Current measured value from sensor
 * @retval Calculated PID output
 */
float PID_Compute(PID_HandleTypeDef *pid, float measured_value)
{
    /* Calculate error */
    float error = pid->setpoint - measured_value;
    
    return PID_ComputeError(pid, error);
}

/**
 * @brief  Compute PID output based on error value directly
 * @param  pid: Pointer to PID handle structure
 * @param  error: Pre-calculated error value
 * @retval Calculated PID output
 */
float PID_ComputeError(PID_HandleTypeDef *pid, float error)
{
    /* Get current time and calculate delta time */
    uint32_t current_time = HAL_GetTick();
    float dt = (float)(current_time - pid->last_time) / 1000.0f;
    
    /* Prevent division by zero and large time steps */
    if (dt <= 0.0f || dt > 1.0f)
    {
        dt = 0.01f;
    }
    
    /* Proportional term */
    float p_term = pid->Kp * error;
    
    /* Integral term with anti-windup */
    pid->integral += error * dt;
    
    /* Apply integral limits (anti-windup) */
    if (pid->integral > pid->integral_max)
    {
        pid->integral = pid->integral_max;
    }
    else if (pid->integral < pid->integral_min)
    {
        pid->integral = pid->integral_min;
    }
    
    float i_term = pid->Ki * pid->integral;
    
    /* Derivative term (on error, with derivative kick prevention) */
    float derivative = (error - pid->prev_error) / dt;
    float d_term = pid->Kd * derivative;
    
    /* Calculate total output */
    float output = p_term + i_term + d_term;
    
    /* Apply output limits */
    if (output > pid->output_max)
    {
        output = pid->output_max;
        /* Anti-windup: if output is saturated, don't accumulate integral */
        if (error > 0.0f)
        {
            pid->integral -= error * dt;
        }
    }
    else if (output < pid->output_min)
    {
        output = pid->output_min;
        /* Anti-windup: if output is saturated, don't accumulate integral */
        if (error < 0.0f)
        {
            pid->integral -= error * dt;
        }
    }
    
    /* Save state for next iteration */
    pid->prev_error = error;
    pid->prev_output = output;
    pid->last_time = current_time;
    
    return output;
}

/**
 * @brief  Reset PID controller state
 * @param  pid: Pointer to PID handle structure
 * @retval None
 */
void PID_Reset(PID_HandleTypeDef *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_output = 0.0f;
    pid->last_time = HAL_GetTick();
}
