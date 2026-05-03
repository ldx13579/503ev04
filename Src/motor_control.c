/*
 * Motor Control Implementation
 * Differential Drive Motor Control with PWM
 */

#include "motor_control.h"

/* External Timer Handle for PWM */
extern TIM_HandleTypeDef htim1;

/* Encoder Counters (if using encoders) */
static volatile int32_t encoder_a_count = 0;
static volatile int32_t encoder_b_count = 0;

/* Current Motor States */
static float current_speed_a = 0.0f;
static float current_speed_b = 0.0f;
static float raw_speed_a = 0.0f;      /* Raw signed speed value */
static float raw_speed_b = 0.0f;      /* Raw signed speed value */
static MotorDirection current_dir_a = MOTOR_STOP;
static MotorDirection current_dir_b = MOTOR_STOP;

/**
 * @brief  Initialize motor control module
 * @retval None
 */
void Motor_Init(void)
{
    /* Initialize GPIO pins for motor direction */
    HAL_GPIO_WritePin(MOTOR_A_IN1_GPIO_Port, MOTOR_A_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_A_IN2_GPIO_Port, MOTOR_A_IN2_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_B_IN1_GPIO_Port, MOTOR_B_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_B_IN2_GPIO_Port, MOTOR_B_IN2_Pin, GPIO_PIN_RESET);
    
    /* Start PWM channels */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    
    /* Set initial PWM values to 0 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    
    /* Reset encoder counts */
    encoder_a_count = 0;
    encoder_b_count = 0;
}

/**
 * @brief  Set PWM duty cycle for a specific channel
 * @param  channel: PWM channel (1 or 2)
 * @param  pulse: PWM pulse value (0-999)
 * @retval None
 */
void Motor_SetPWM(uint8_t channel, uint16_t pulse)
{
    if (channel == 1)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
    }
    else if (channel == 2)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, pulse);
    }
}

/**
 * @brief  Set motor speed using percentage (0-100%)
 * @param  speed_a: Speed for motor A (-100 to 100, negative for reverse)
 * @param  speed_b: Speed for motor B (-100 to 100, negative for reverse)
 * @retval None
 */
void Motor_SetSpeed(float speed_a, float speed_b)
{
    MotorDirection dir_a = MOTOR_FORWARD;
    MotorDirection dir_b = MOTOR_FORWARD;
    float abs_speed_a = speed_a;
    float abs_speed_b = speed_b;
    
    /* Save raw signed speed values first */
    raw_speed_a = speed_a;
    raw_speed_b = speed_b;
    
    /* Handle negative speeds (reverse direction) */
    if (speed_a < 0.0f)
    {
        dir_a = MOTOR_BACKWARD;
        abs_speed_a = -speed_a;
    }
    
    if (speed_b < 0.0f)
    {
        dir_b = MOTOR_BACKWARD;
        abs_speed_b = -speed_b;
    }
    
    /* Clamp speed to valid range */
    if (abs_speed_a > MOTOR_MAX_SPEED) abs_speed_a = MOTOR_MAX_SPEED;
    if (abs_speed_a < MOTOR_MIN_SPEED) abs_speed_a = MOTOR_MIN_SPEED;
    if (abs_speed_b > MOTOR_MAX_SPEED) abs_speed_b = MOTOR_MAX_SPEED;
    if (abs_speed_b < MOTOR_MIN_SPEED) abs_speed_b = MOTOR_MIN_SPEED;
    
    /* Set direction */
    Motor_SetDirection(dir_a, dir_b);
    
    /* Calculate PWM values */
    uint16_t pwm_a = (uint16_t)((abs_speed_a / MOTOR_MAX_SPEED) * MOTOR_PWM_MAX);
    uint16_t pwm_b = (uint16_t)((abs_speed_b / MOTOR_MAX_SPEED) * MOTOR_PWM_MAX);
    
    /* Set PWM */
    Motor_SetPWM(1, pwm_a);
    Motor_SetPWM(2, pwm_b);
    
    /* Save current state */
    current_speed_a = abs_speed_a;
    current_speed_b = abs_speed_b;
}

/**
 * @brief  Set motor direction
 * @param  dir_a: Direction for motor A
 * @param  dir_b: Direction for motor B
 * @retval None
 */
void Motor_SetDirection(MotorDirection dir_a, MotorDirection dir_b)
{
    /* Motor A Direction Control */
    switch (dir_a)
    {
        case MOTOR_FORWARD:
            HAL_GPIO_WritePin(MOTOR_A_IN1_GPIO_Port, MOTOR_A_IN1_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_A_IN2_GPIO_Port, MOTOR_A_IN2_Pin, GPIO_PIN_RESET);
            break;
            
        case MOTOR_BACKWARD:
            HAL_GPIO_WritePin(MOTOR_A_IN1_GPIO_Port, MOTOR_A_IN1_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_A_IN2_GPIO_Port, MOTOR_A_IN2_Pin, GPIO_PIN_SET);
            break;
            
        case MOTOR_BRAKE:
            HAL_GPIO_WritePin(MOTOR_A_IN1_GPIO_Port, MOTOR_A_IN1_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_A_IN2_GPIO_Port, MOTOR_A_IN2_Pin, GPIO_PIN_SET);
            break;
            
        case MOTOR_STOP:
        default:
            HAL_GPIO_WritePin(MOTOR_A_IN1_GPIO_Port, MOTOR_A_IN1_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_A_IN2_GPIO_Port, MOTOR_A_IN2_Pin, GPIO_PIN_RESET);
            break;
    }
    
    /* Motor B Direction Control */
    switch (dir_b)
    {
        case MOTOR_FORWARD:
            HAL_GPIO_WritePin(MOTOR_B_IN1_GPIO_Port, MOTOR_B_IN1_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_B_IN2_GPIO_Port, MOTOR_B_IN2_Pin, GPIO_PIN_RESET);
            break;
            
        case MOTOR_BACKWARD:
            HAL_GPIO_WritePin(MOTOR_B_IN1_GPIO_Port, MOTOR_B_IN1_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_B_IN2_GPIO_Port, MOTOR_B_IN2_Pin, GPIO_PIN_SET);
            break;
            
        case MOTOR_BRAKE:
            HAL_GPIO_WritePin(MOTOR_B_IN1_GPIO_Port, MOTOR_B_IN1_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_B_IN2_GPIO_Port, MOTOR_B_IN2_Pin, GPIO_PIN_SET);
            break;
            
        case MOTOR_STOP:
        default:
            HAL_GPIO_WritePin(MOTOR_B_IN1_GPIO_Port, MOTOR_B_IN1_Pin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_B_IN2_GPIO_Port, MOTOR_B_IN2_Pin, GPIO_PIN_RESET);
            break;
    }
    
    /* Save current direction */
    current_dir_a = dir_a;
    current_dir_b = dir_b;
}

/**
 * @brief  Stop both motors (coast)
 * @retval None
 */
void Motor_Stop(void)
{
    Motor_SetSpeed(0.0f, 0.0f);
    Motor_SetDirection(MOTOR_STOP, MOTOR_STOP);
}

/**
 * @brief  Brake both motors (active stop)
 * @retval None
 */
void Motor_Brake(void)
{
    Motor_SetPWM(1, MOTOR_PWM_MAX);
    Motor_SetPWM(2, MOTOR_PWM_MAX);
    Motor_SetDirection(MOTOR_BRAKE, MOTOR_BRAKE);
}

/**
 * @brief  Move forward with specified speed
 * @param  speed: Speed percentage (0-100)
 * @retval None
 */
void Motor_MoveForward(float speed)
{
    Motor_SetSpeed(speed, speed);
}

/**
 * @brief  Move backward with specified speed
 * @param  speed: Speed percentage (0-100)
 * @retval None
 */
void Motor_MoveBackward(float speed)
{
    Motor_SetSpeed(-speed, -speed);
}

/**
 * @brief  Turn left (differential drive)
 * @param  speed: Speed percentage (0-100)
 * @retval None
 */
void Motor_TurnLeft(float speed)
{
    Motor_SetSpeed(speed * 0.5f, speed);
}

/**
 * @brief  Turn right (differential drive)
 * @param  speed: Speed percentage (0-100)
 * @retval None
 */
void Motor_TurnRight(float speed)
{
    Motor_SetSpeed(speed, speed * 0.5f);
}

/**
 * @brief  Spin left in place
 * @param  speed: Speed percentage (0-100)
 * @retval None
 */
void Motor_SpinLeft(float speed)
{
    Motor_SetSpeed(-speed, speed);
}

/**
 * @brief  Spin right in place
 * @param  speed: Speed percentage (0-100)
 * @retval None
 */
void Motor_SpinRight(float speed)
{
    Motor_SetSpeed(speed, -speed);
}

/**
 * @brief  Initialize encoder inputs
 * @retval None
 */
void Motor_EncoderInit(void)
{
    /* Encoder pins would be configured here */
    /* This is a placeholder - actual implementation depends on hardware */
    encoder_a_count = 0;
    encoder_b_count = 0;
}

/**
 * @brief  Get encoder count for motor A
 * @retval Encoder count value
 */
int32_t Motor_GetEncoderA(void)
{
    return encoder_a_count;
}

/**
 * @brief  Get encoder count for motor B
 * @retval Encoder count value
 */
int32_t Motor_GetEncoderB(void)
{
    return encoder_b_count;
}

/**
 * @brief  Reset both encoder counters
 * @retval None
 */
void Motor_ResetEncoders(void)
{
    encoder_a_count = 0;
    encoder_b_count = 0;
}

/* Encoder Interrupt Handlers (if using interrupt-based encoders) */
/* These would be called from EXTI interrupt handlers */
void Motor_EncoderA_ISR(void)
{
    /* Update encoder count based on raw speed sign (avoids direction variable lag) */
    if (raw_speed_a > 0.0f)
    {
        encoder_a_count++;
    }
    else if (raw_speed_a < 0.0f)
    {
        encoder_a_count--;
    }
}

void Motor_EncoderB_ISR(void)
{
    /* Update encoder count based on raw speed sign (avoids direction variable lag) */
    if (raw_speed_b > 0.0f)
    {
        encoder_b_count++;
    }
    else if (raw_speed_b < 0.0f)
    {
        encoder_b_count--;
    }
}
