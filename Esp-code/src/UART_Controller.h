/**
* @brief Init UART Stack (ESP32 <-> STM32 link)
* @param None
* @retval None */
#pragma once
#include <Arduino.h>
#include <HardwareSerial.h>

// -----------------------------------------------------------------------
// UART port / pins used for the ESP32 <-> STM32 link.
// Adjust STM32_UART_RX_PIN / STM32_UART_TX_PIN to match your wiring -
// these three are the only board-specific values in this file.
// -----------------------------------------------------------------------
#define STM32_UART_PORT    2          // Serial2
#define STM32_UART_BAUD    115200
#define STM32_UART_RX_PIN  37
#define STM32_UART_TX_PIN  38

void Init_UART();

extern HardwareSerial *stm32Serial;   // <-- GLOBAL ACCESS, mirrors "characteristic" in BLE

/**
* @brief Send Data to STM32 over UART
* @param None
* @retval None */
void UART_SendData(const char *data);

/**
 * @brief send log data to stm32 over uart (mirrors BLE_logupadte)
 */
 void UART_logupdate(const char *);
    void Uart_file(const char *);
/**
 * @brief live log
*/
/**
* @brief Tick function Data Recieved On UART
* @param None
* @retval None */
void UARTController_Task();