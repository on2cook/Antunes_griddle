/**
 ******************************************************************************
 * @file                   : new_encoder.h
 * @brief                  : Header file for the new encoder functionalities
 * @author                 : Shubham Sehrawat
 ******************************************************************************
 *
 * COPYRIGHT(c) 2024 On2Cook India Pvt. Ltd.
 *
 ******************************************************************************
 */

#ifndef NEW_ENCODER_H
#define NEW_ENCODER_H

/* Includes --------------------------------------------------------------------------------------------------------------------------------------------------------*/
#include <Arduino.h>
#include <string.h>
#include "stdbool.h"
#include "driver/uart.h"
#include <SoftwareSerial.h>

/* Defines --------------------------------------------------------------------------------------------------------------------------------------------------------*/
/* Add any necessary defines here */

/* Export Variables --------------------------------------------------------------------------------------------------------------------------------------------*/
/* Define extern variables here */
extern int currentIndButtonState;
extern int currentMagButtonState;
extern int previousIndButtonState;
extern int previousMagButtonState;

/* Enums ----------------------------------------------------------------------------------------------------------------------------------------------------------*/
enum ButtonState {
    BUTTON_SINGLE_PRESS = 1,
    BUTTON_DOUBLE_PRESS,
    BUTTON_LONG_PRESS,
    BUTTON_UNKNOWN
};

typedef enum
{
    ZERO_BAR = 0,
    ONE_BAR,
    TWO_BAR,
    THREE_BAR,
    FOUR_BAR
} Temprature_Bar;

typedef enum
{
    ZERO_LEVEL = 0,
    ONE_LEVEL,
    TWO_LEVEL,
    THREE_LEVEL,
    FOUR_LEVEL,
    FIVE_LEVEL,
    SIX_LEVEL,
    SEVEN_LEVEL,
    EIGHT_LEVEL,
    NINE_LEVEL,
    TEN_LEVEL,
} Power_Bar;

/* Function Prototypes -------------------------------------------------------------------------------------------------------------------------------------------*/
void Update_Blink_State();
/**
 * @brief Displays the state of the stirrer.
 * @param ON_OFF - true to turn on, false to turn off.
 */

void Drawstirrer(unsigned char ON_OFF);
void Display_stirrer(unsigned char ON_OFF);
void Display_stirrer_mag(unsigned char ON_OFF);

/**
 * @brief Displays the state of the pump.
 * @param ON_OFF - true to turn on, false to turn off.
 */
void Display_pump(unsigned char state);
void Display_pump_mag(unsigned char ON_OFF);
/**
 * @brief Displays the state of the exhaust.
 * @param ON_OFF - true to turn on, false to turn off.
 */
void Display_purge(unsigned char ON_OFF);
void Display_purge_mag(unsigned char ON_OFF);
/**
 * @brief Displays the BLE state.
 * @param ON_OFF - true to turn on, false to turn off.
 */
void Display_BLE(bool ON_OFF);
void Display_BLE_1(bool ON_OFF);
/**
 * @brief Displays the temperature bar level.
 * @param level - Temperature bar level to display.
 */
void Display_Temperature_Bar(Temprature_Bar level);

/**
 * @brief Displays the power bar level.
 * @param level - Power bar level to display.
 */
void Display_Power_Bar(Power_Bar level);

/**
 * @brief Displays the timer in seconds.
 * @param Seconds - Timer duration in seconds.
 */
void Display_Timer(uint16_t Seconds);

/**
 * @brief Displays characters on the display.
 * @param Display_String - String to display.
 */
void Display_Characters(const char *Display_String);

/**
 * @brief Calculates the CRC-16 checksum using polynomial 0xA001.
 * @param data - Pointer to the data buffer.
 * @param length - Length of the data buffer.
 * @retval The calculated CRC-16 checksum.
 */
uint16_t calculate_crc(uint8_t *data, uint8_t length);

/**
 * @brief Reads the button state of Ind.
 */
void Read_Button_State_Ind();

/**
 * @brief Reads the button state of Mag.
 */
void Read_Button_State_Mag();  

/**
 * @brief Draws a centered string on the display.
 * @param buf - String to be displayed.
 * @param x - X-coordinate for the center position.
 * @param y - Y-coordinate for the center position.
 */
void drawCentreStrings(const String &buf, int x, int y);

/**
 * @brief Draws a centered character string on the display.
 * @param buf - Character array to be displayed.
 * @param x - X-coordinate for the center position.
 * @param y - Y-coordinate for the center position.
 */
void drawCentreStrings(const char *buf, int x, int y);
void Display_Centered_Second_Line(const char *Display_String);
#endif // NEW_ENCODER_H
