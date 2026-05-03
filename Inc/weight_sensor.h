/*
 * Weight Sensor Header File
 * HX711 ADC for Ball Detection and Counting
 */

#ifndef __WEIGHT_SENSOR_H
#define __WEIGHT_SENSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* HX711 Configuration */
#define HX711_GAIN_128     1
#define HX711_GAIN_64      3
#define HX711_GAIN_32      2

/* Ball Detection Thresholds */
#define BALL_WEIGHT_MIN    1000    /* Minimum weight change for a ball (calibrated value) */
#define BALL_WEIGHT_MAX    5000    /* Maximum weight change for a single ball */
#define DEBOUNCE_SAMPLES   3       /* Number of samples for debouncing */

/* Weight Sensor Structure */
typedef struct {
    int32_t offset;           /* Tare offset value */
    float scale;              /* Calibration scale factor */
    int32_t last_reading;     /* Last raw reading */
    int32_t previous_weight;  /* Previous weight for change detection */
    uint8_t gain;             /* Current gain setting */
    bool is_calibrated;       /* Calibration status */
} WeightSensor_HandleTypeDef;

/* Function Prototypes */
void WeightSensor_Init(void);
void WeightSensor_SetGain(uint8_t gain);
int32_t WeightSensor_ReadRaw(void);
int32_t WeightSensor_ReadAverage(uint8_t samples);
void WeightSensor_Tare(uint8_t samples);
void WeightSensor_Calibrate(float known_weight, uint8_t samples);
float WeightSensor_GetWeight(uint8_t samples);
bool WeightSensor_CheckBall(void);
void WeightSensor_Reset(void);
void WeightSensor_SetThreshold(int32_t min_threshold, int32_t max_threshold);
int32_t WeightSensor_GetLastChange(void);

#ifdef __cplusplus
}
#endif

#endif /* __WEIGHT_SENSOR_H */
