/*
 * Bluetooth Communication Header File
 * HC-05/HC-06 Bluetooth Module for Data Transmission
 */

#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* Bluetooth Configuration */
#define BT_BAUDRATE        115200
#define BT_BUFFER_SIZE     256
#define BT_MAX_DATA_SIZE   128

/* Command Definitions */
#define BT_CMD_PING        "PING"
#define BT_CMD_GET_COUNT   "GET_COUNT"
#define BT_CMD_GET_STATUS  "GET_STATUS"
#define BT_CMD_RESET       "RESET"
#define BT_CMD_START       "START"
#define BT_CMD_STOP        "STOP"
#define BT_CMD_SET_MODE    "SET_MODE"

/* Response Codes */
#define BT_RESP_OK         "OK\r\n"
#define BT_RESP_ERROR      "ERROR\r\n"
#define BT_RESP_ACK        "ACK\r\n"

/* Data Packet Structure for Heat Map */
typedef struct {
    uint16_t ball_count;      /* Number of balls collected */
    uint32_t timestamp;       /* Time stamp in seconds */
    float latitude;           /* Latitude (if GPS available) */
    float longitude;          /* Longitude (if GPS available) */
    uint16_t x_position;      /* Relative X position in area */
    uint16_t y_position;      /* Relative Y position in area */
    uint8_t status;           /* Robot status */
} BallDataPacket;

/* Robot Status */
#define STATUS_IDLE         0
#define STATUS_SEARCHING    1
#define STATUS_TRACKING     2
#define STATUS_COLLECTING   3
#define STATUS_ERROR        4

/* Function Prototypes */
void Bluetooth_Init(void);
HAL_StatusTypeDef Bluetooth_SendString(uint8_t *str);
HAL_StatusTypeDef Bluetooth_SendData(uint8_t *data, uint16_t length);
HAL_StatusTypeDef Bluetooth_ReceiveData(uint8_t *buffer, uint16_t max_length, uint32_t timeout);
void Bluetooth_SendBallData(uint16_t count, uint32_t timestamp);
void Bluetooth_SendStatus(uint8_t status, uint16_t ball_count);
void Bluetooth_SendHeatMapData(BallDataPacket *packet);
bool Bluetooth_IsConnected(void);
void Bluetooth_ProcessCommand(uint8_t *command);
void Bluetooth_IRQHandler(void);
uint16_t Bluetooth_GetAvailableBytes(void);
void Bluetooth_ClearBuffer(void);

#ifdef __cplusplus
}
#endif

#endif /* __BLUETOOTH_H */
