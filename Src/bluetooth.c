/*
 * Bluetooth Communication Implementation
 * HC-05/HC-06 Bluetooth Module for Data Transmission
 */

#include "bluetooth.h"
#include "motor_control.h"
#include <stdio.h>
#include <stdarg.h>

/* External UART Handle */
extern UART_HandleTypeDef huart2;

/* Receive Buffer */
static uint8_t bt_rx_buffer[BT_BUFFER_SIZE];
static uint16_t bt_rx_head = 0;
static uint16_t bt_rx_tail = 0;

/* Connection Status */
static bool bt_connected = false;

/* Global Variables for Robot State */
extern uint16_t ball_count;
extern uint8_t robot_status;

/**
 * @brief  Initialize Bluetooth module
 * @retval None
 */
void Bluetooth_Init(void)
{
    /* Clear buffer */
    memset(bt_rx_buffer, 0, BT_BUFFER_SIZE);
    bt_rx_head = 0;
    bt_rx_tail = 0;
    
    /* Enable UART receive interrupt */
    HAL_UART_Receive_IT(&huart2, &bt_rx_buffer[bt_rx_head], 1);
    
    bt_connected = false;
    
    /* Send welcome message */
    Bluetooth_SendString((uint8_t*)"Smart Ball Caddy Ready\r\n");
}

/**
 * @brief  Send a string via Bluetooth
 * @param  str: String to send
 * @retval HAL status
 */
HAL_StatusTypeDef Bluetooth_SendString(uint8_t *str)
{
    uint16_t length = strlen((char*)str);
    return Bluetooth_SendData(str, length);
}

/**
 * @brief  Send raw data via Bluetooth
 * @param  data: Data buffer
 * @param  length: Length of data
 * @retval HAL status
 */
HAL_StatusTypeDef Bluetooth_SendData(uint8_t *data, uint16_t length)
{
    if (length > BT_MAX_DATA_SIZE)
    {
        return HAL_ERROR;
    }
    
    return HAL_UART_Transmit(&huart2, data, length, 1000);
}

/**
 * @brief  Receive data from Bluetooth with timeout
 * @param  buffer: Buffer to store received data
 * @param  max_length: Maximum length to receive
 * @param  timeout: Timeout in milliseconds
 * @retval HAL status
 */
HAL_StatusTypeDef Bluetooth_ReceiveData(uint8_t *buffer, uint16_t max_length, uint32_t timeout)
{
    uint16_t index = 0;
    uint32_t start_time = HAL_GetTick();
    
    while (index < max_length - 1)
    {
        if (bt_rx_head != bt_rx_tail)
        {
            buffer[index++] = bt_rx_buffer[bt_rx_tail];
            bt_rx_tail = (bt_rx_tail + 1) % BT_BUFFER_SIZE;
        }
        else
        {
            if (HAL_GetTick() - start_time > timeout)
            {
                break;
            }
        }
    }
    
    buffer[index] = '\0';
    
    return (index > 0) ? HAL_OK : HAL_TIMEOUT;
}

/**
 * @brief  Send ball collection data
 * @param  count: Number of balls collected
 * @param  timestamp: Time stamp
 * @retval None
 */
void Bluetooth_SendBallData(uint16_t count, uint32_t timestamp)
{
    char buffer[64];
    
    /* Format: BALL:<count>,<timestamp>\r\n */
    sprintf(buffer, "BALL:%d,%lu\r\n", count, timestamp);
    
    Bluetooth_SendString((uint8_t*)buffer);
}

/**
 * @brief  Send robot status
 * @param  status: Robot status code
 * @param  ball_count: Current ball count
 * @retval None
 */
void Bluetooth_SendStatus(uint8_t status, uint16_t ball_count)
{
    char buffer[64];
    char *status_str;
    
    switch (status)
    {
        case STATUS_IDLE:
            status_str = "IDLE";
            break;
        case STATUS_SEARCHING:
            status_str = "SEARCHING";
            break;
        case STATUS_TRACKING:
            status_str = "TRACKING";
            break;
        case STATUS_COLLECTING:
            status_str = "COLLECTING";
            break;
        case STATUS_ERROR:
            status_str = "ERROR";
            break;
        default:
            status_str = "UNKNOWN";
            break;
    }
    
    /* Format: STATUS:<status>,<count>\r\n */
    sprintf(buffer, "STATUS:%s,%d\r\n", status_str, ball_count);
    
    Bluetooth_SendString((uint8_t*)buffer);
}

/**
 * @brief  Send heat map data packet
 * @param  packet: Pointer to BallDataPacket structure
 * @retval None
 */
void Bluetooth_SendHeatMapData(BallDataPacket *packet)
{
    char buffer[128];
    
    /* Format: HEAT:<count>,<timestamp>,<lat>,<lon>,<x>,<y>,<status>\r\n */
    sprintf(buffer, "HEAT:%d,%lu,%.6f,%.6f,%d,%d,%d\r\n",
            packet->ball_count,
            packet->timestamp,
            packet->latitude,
            packet->longitude,
            packet->x_position,
            packet->y_position,
            packet->status);
    
    Bluetooth_SendString((uint8_t*)buffer);
}

/**
 * @brief  Check if Bluetooth is connected
 * @retval true if connected, false otherwise
 */
bool Bluetooth_IsConnected(void)
{
    return bt_connected;
}

/**
 * @brief  Process received command
 * @param  command: Command string
 * @retval None
 */
void Bluetooth_ProcessCommand(uint8_t *command)
{
    char response[64];
    bool valid_command = false;
    
    /* Remove trailing whitespace and newlines */
    char *cmd = (char*)command;
    
    /* PING command */
    if (strncmp(cmd, BT_CMD_PING, 4) == 0)
    {
        valid_command = true;
        Bluetooth_SendString((uint8_t*)BT_RESP_ACK);
    }
    /* GET_COUNT command */
    else if (strncmp(cmd, BT_CMD_GET_COUNT, 9) == 0)
    {
        valid_command = true;
        sprintf(response, "COUNT:%d\r\n", ball_count);
        Bluetooth_SendString((uint8_t*)response);
    }
    /* GET_STATUS command */
    else if (strncmp(cmd, BT_CMD_GET_STATUS, 10) == 0)
    {
        valid_command = true;
        Bluetooth_SendStatus(robot_status, ball_count);
    }
    /* RESET command */
    else if (strncmp(cmd, BT_CMD_RESET, 5) == 0)
    {
        valid_command = true;
        
        /* Stop motors */
        Motor_Stop();
        
        /* Reset encoder counts */
        Motor_ResetEncoders();
        
        /* Reset ball count */
        ball_count = 0;
        
        /* Reset robot status to idle */
        robot_status = STATUS_IDLE;
        
        Bluetooth_SendString((uint8_t*)BT_RESP_OK);
    }
    /* START command */
    else if (strncmp(cmd, BT_CMD_START, 5) == 0)
    {
        valid_command = true;
        robot_status = STATUS_SEARCHING;
        Bluetooth_SendString((uint8_t*)BT_RESP_OK);
    }
    /* STOP command */
    else if (strncmp(cmd, BT_CMD_STOP, 4) == 0)
    {
        valid_command = true;
        robot_status = STATUS_IDLE;
        Motor_Stop();
        Bluetooth_SendString((uint8_t*)BT_RESP_OK);
    }
    /* Unknown command */
    else
    {
        Bluetooth_SendString((uint8_t*)BT_RESP_ERROR);
    }
    
    /* Set connected flag when valid command received */
    if (valid_command)
    {
        bt_connected = true;
    }
}

/**
 * @brief  UART interrupt handler for Bluetooth
 * @retval None
 */
void Bluetooth_IRQHandler(void)
{
    static uint8_t line_buffer[BT_MAX_DATA_SIZE];
    static uint16_t line_index = 0;
    uint8_t received_char;
    
    /* Get received character from buffer */
    received_char = bt_rx_buffer[bt_rx_head];
    
    /* Check for end of line */
    if (received_char == '\r' || received_char == '\n')
    {
        if (line_index > 0)
        {
            line_buffer[line_index] = '\0';
            Bluetooth_ProcessCommand(line_buffer);
            line_index = 0;
        }
    }
    else if (received_char == '\b' || received_char == 0x7F)
    {
        /* Backspace */
        if (line_index > 0)
        {
            line_index--;
        }
    }
    else
    {
        /* Regular character */
        if (line_index < BT_MAX_DATA_SIZE - 1)
        {
            line_buffer[line_index++] = received_char;
        }
    }
    
    /* Move head pointer */
    bt_rx_head = (bt_rx_head + 1) % BT_BUFFER_SIZE;
    
    /* Restart UART receive */
    HAL_UART_Receive_IT(&huart2, &bt_rx_buffer[bt_rx_head], 1);
}

/**
 * @brief  Get number of available bytes in receive buffer
 * @retval Number of bytes available
 */
uint16_t Bluetooth_GetAvailableBytes(void)
{
    if (bt_rx_head >= bt_rx_tail)
    {
        return bt_rx_head - bt_rx_tail;
    }
    else
    {
        return BT_BUFFER_SIZE - bt_rx_tail + bt_rx_head;
    }
}

/**
 * @brief  Clear receive buffer
 * @retval None
 */
void Bluetooth_ClearBuffer(void)
{
    bt_rx_head = 0;
    bt_rx_tail = 0;
    memset(bt_rx_buffer, 0, BT_BUFFER_SIZE);
}

/* UART Receive Complete Callback */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        Bluetooth_IRQHandler();
    }
}

/**
 * @brief  Send formatted string (printf-like)
 * @param  format: Format string
 * @param  ...: Variable arguments
 * @retval None
 */
void Bluetooth_Printf(const char *format, ...)
{
    char buffer[BT_MAX_DATA_SIZE];
    va_list args;
    
    va_start(args, format);
    vsnprintf(buffer, BT_MAX_DATA_SIZE, format, args);
    va_end(args);
    
    Bluetooth_SendString((uint8_t*)buffer);
}
