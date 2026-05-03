/*
 * Weight Sensor Implementation
 * HX711 ADC for Ball Detection and Counting
 */

#include "weight_sensor.h"

/* Weight Sensor Handle */
static WeightSensor_HandleTypeDef hx711;

/* Threshold Values */
static int32_t ball_weight_min = BALL_WEIGHT_MIN;
static int32_t ball_weight_max = BALL_WEIGHT_MAX;
static int32_t last_weight_change = 0;

/* Ball Detection State */
static uint8_t ball_detected_counter = 0;
static bool ball_was_detected = false;

/**
 * @brief  Initialize HX711 weight sensor
 * @retval None
 */
void WeightSensor_Init(void)
{
    /* Initialize GPIO pins */
    HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
    
    /* Initialize handle structure */
    hx711.offset = 0;
    hx711.scale = 1.0f;
    hx711.last_reading = 0;
    hx711.previous_weight = 0;
    hx711.gain = HX711_GAIN_128;
    hx711.is_calibrated = false;
    
    /* Set default gain */
    WeightSensor_SetGain(HX711_GAIN_128);
    
    /* Perform initial readings */
    for (uint8_t i = 0; i < 3; i++)
    {
        WeightSensor_ReadRaw();
        HAL_Delay(10);
    }
    
    /* Tare the sensor */
    WeightSensor_Tare(10);
    
    /* Reset detection state */
    ball_detected_counter = 0;
    ball_was_detected = false;
    last_weight_change = 0;
}

/**
 * @brief  Set HX711 gain setting
 * @param  gain: Gain value (HX711_GAIN_128, HX711_GAIN_64, HX711_GAIN_32)
 * @retval None
 */
void WeightSensor_SetGain(uint8_t gain)
{
    hx711.gain = gain;
    
    /* Perform a dummy read to set the gain */
    WeightSensor_ReadRaw();
}

/**
 * @brief  Read raw 24-bit value from HX711
 * @retval 24-bit signed value extended to 32-bit
 */
int32_t WeightSensor_ReadRaw(void)
{
    uint32_t count = 0;
    uint8_t i;
    
    /* Wait for HX711 to be ready (DT pin low) */
    uint32_t timeout = 100000;
    while (HAL_GPIO_ReadPin(HX711_DT_GPIO_Port, HX711_DT_Pin) == GPIO_PIN_SET)
    {
        if (--timeout == 0)
        {
            return 0;  /* Timeout */
        }
    }
    
    /* Read 24 bits */
    for (i = 0; i < 24; i++)
    {
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_SET);
        count = count << 1;
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
        
        if (HAL_GPIO_ReadPin(HX711_DT_GPIO_Port, HX711_DT_Pin) == GPIO_PIN_SET)
        {
            count++;
        }
    }
    
    /* Send additional clock pulses to set gain for next reading */
    for (i = 0; i < hx711.gain; i++)
    {
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
    }
    
    /* Convert 24-bit two's complement to 32-bit signed */
    if (count & 0x800000)
    {
        count |= 0xFF000000;
    }
    
    hx711.last_reading = (int32_t)count;
    
    return (int32_t)count;
}

/**
 * @brief  Read multiple samples and return average
 * @param  samples: Number of samples to average
 * @retval Averaged raw reading
 */
int32_t WeightSensor_ReadAverage(uint8_t samples)
{
    int64_t sum = 0;
    
    if (samples == 0) samples = 1;
    
    for (uint8_t i = 0; i < samples; i++)
    {
        sum += WeightSensor_ReadRaw();
        HAL_Delay(1);
    }
    
    return (int32_t)(sum / samples);
}

/**
 * @brief  Tare the weight sensor (set zero point)
 * @param  samples: Number of samples for averaging
 * @retval None
 */
void WeightSensor_Tare(uint8_t samples)
{
    int32_t average = WeightSensor_ReadAverage(samples);
    hx711.offset = average;
    hx711.previous_weight = 0;
}

/**
 * @brief  Calibrate the sensor with a known weight
 * @param  known_weight: Known calibration weight value
 * @param  samples: Number of samples for averaging
 * @retval None
 */
void WeightSensor_Calibrate(float known_weight, uint8_t samples)
{
    /* First, tare the sensor */
    WeightSensor_Tare(samples);
    
    /* Read with known weight */
    int32_t reading = WeightSensor_ReadAverage(samples);
    
    /* Calculate scale factor */
    if (known_weight != 0)
    {
        hx711.scale = (float)(reading - hx711.offset) / known_weight;
    }
    else
    {
        hx711.scale = 1.0f;
    }
    
    hx711.is_calibrated = true;
}

/**
 * @brief  Get current weight in calibrated units
 * @param  samples: Number of samples for averaging
 * @retval Weight value
 */
float WeightSensor_GetWeight(uint8_t samples)
{
    int32_t reading = WeightSensor_ReadAverage(samples);
    
    if (hx711.scale == 0)
    {
        return 0.0f;
    }
    
    return (float)(reading - hx711.offset) / hx711.scale;
}

/**
 * @brief  Check if a ball has been added to the bucket
 * @retval true if ball detected, false otherwise
 */
bool WeightSensor_CheckBall(void)
{
    int32_t current_reading;
    int32_t weight_change;
    bool ball_detected = false;
    
    /* Read current weight */
    current_reading = WeightSensor_ReadAverage(DEBOUNCE_SAMPLES);
    
    /* Calculate weight change from previous reading */
    weight_change = current_reading - hx711.previous_weight;
    
    /* Check for positive weight change (ball added) */
    if (weight_change > ball_weight_min && weight_change < ball_weight_max)
    {
        /* Debounce: require multiple consecutive readings */
        ball_detected_counter++;
        
        if (ball_detected_counter >= DEBOUNCE_SAMPLES)
        {
            /* Ball detected */
            ball_detected = true;
            ball_was_detected = true;
            last_weight_change = weight_change;
            
            /* Update previous weight for next detection */
            hx711.previous_weight = current_reading;
            
            /* Reset counter */
            ball_detected_counter = 0;
        }
    }
    else
    {
        /* Reset counter if weight change is not in valid range */
        if (weight_change < ball_weight_min / 2)
        {
            ball_detected_counter = 0;
        }
    }
    
    return ball_detected;
}

/**
 * @brief  Reset weight sensor detection state
 * @retval None
 */
void WeightSensor_Reset(void)
{
    ball_detected_counter = 0;
    ball_was_detected = false;
    last_weight_change = 0;
    
    /* Re-tare the sensor */
    WeightSensor_Tare(5);
}

/**
 * @brief  Set custom weight thresholds for ball detection
 * @param  min_threshold: Minimum weight change to detect
 * @param  max_threshold: Maximum weight change for single ball
 * @retval None
 */
void WeightSensor_SetThreshold(int32_t min_threshold, int32_t max_threshold)
{
    if (min_threshold > 0 && max_threshold > min_threshold)
    {
        ball_weight_min = min_threshold;
        ball_weight_max = max_threshold;
    }
}

/**
 * @brief  Get the last detected weight change
 * @retval Last weight change value
 */
int32_t WeightSensor_GetLastChange(void)
{
    return last_weight_change;
}
