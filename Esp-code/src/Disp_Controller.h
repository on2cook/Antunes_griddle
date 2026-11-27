/**
 ******************************************************************************
 * @file                   : Disp_Controller.h
 * @brief                  : Header for Disp_Controller.c
 * @author                 : Zeel
 ******************************************************************************
 *
 * COPYRIGHT(c) 2024 On2Cook India Pvt. Ltd.
 *
 ******************************************************************************
 */
#ifndef DISP_CONTROLLER_H
#define DISP_CONTROLLER_H

/* Includes --------------------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Includes */
#include <SimpleMenu.h>  // Common to both versions

#ifdef USE_OLDENCODER
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH1106.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSerif9pt7b.h>
#include <Fonts/FreeMono9pt7b.h>
#include "pins.h"
#else
#include <SoftwareSerial.h>
#include <Wire.h>
#include "New_Encoder.h"
#endif
/* END Includes */

/* Defines --------------------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Defines */
// #define USE_OLDENCODER  // Comment this line to use the new encoder implementation

enum
{
    DISP_IND,
    DISP_MAG
};
/* END Defines */

/* Export Variables --------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Extern */
#ifndef USE_OLDENCODER
extern volatile uint8_t update_data;
extern char FW_version[];
extern char Date_code[];
#endif
/* END Extern */

/* Function Prototypes --------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Function Prototypes */

/**
 * @brief Convert Time Value From Seconds to Hour, Min, Seconds
 * @param uint32_t seconds - Seconds value which needs to be Converted
 * @param uint16_t *h - Pointer Variable in Which Hour Value will Be Stored
 * @param uint16_t *m - Pointer Variable in Which Minute Value will Be Stored
 * @param uint16_t *s - Pointer Variable in Which Seconds Value will Be Stored
 * @retval None
 */
void secondsToHMS(uint32_t seconds, uint16_t *h, uint16_t *m, uint16_t *s);

/**
 * @brief Initialize Both OLED Displays
 * @param None
 * @retval None
 */
#ifdef USE_OLDENCODER
void Init_Displays(); // Typo preserved from old encoder version
#else
void Init_Displays();
#endif

/**
 * @brief Select Display from Two Displays
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @retval None
 */
void Display_SelectDisplay(uint8_t selectDisp);

/**
 * @brief Display Menu Name
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param char *data - Char array containing text to be printed
 * @retval None
 */
void Display_PrintMenu(uint8_t selectDisp, char *data);

/**
 * @brief Display Menu Name
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param String data - String variable containing text to be printed
 * @retval None
 */
void Display_PrintMenu(uint8_t selectDisp, String data);

/**
 * @brief Display Menu Name with Three Lines
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param char *data1 - First line of text
 * @param char *data2 - Second line of text
 * @param char *data3 - Third line of text
 * @retval None
 */
void Display_PrintMenu(uint8_t selectDisp, char *data1, char *data2);
/**
 * @brief Display Time in Min and Seconds
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param uint32_t time_secs - Time in seconds to be printed (uint16_t for new encoder)
 * @retval None
 */
void Display_PrintTimeMin(uint8_t selectDisp, uint32_t time_secs);

/**
 * @brief Display Power Value
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param uint8_t power - Power Value in Percentage
 * @retval None
 */
void Display_PrintPower(uint8_t selectDisp, uint8_t power);

/**
 * @brief Display Recipe Name
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param char *data - Pointer to Char Array containing Recipe Name
 * @retval None
 */
void Display_PrintRecipe(uint8_t selectDisp, char *data);
void Display_PrintRecipe1(uint8_t selectDisp, char *data);
/**
 * @brief Display Ingredient Name
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param uint8_t cur_ing - Index Number of Current Ingredient to be Displayed
 * @param uint8_t total_ing - Total Ingredients
 * @param char *data - Pointer to Char Array containing Ingredient Name
 * @retval None
 */
void Display_PrintIngredient(uint8_t selectDisp, uint8_t cur_ing, uint8_t total_ing, char *data);

/**
 * @brief Display Weight
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param char *data - Pointer to Char Array containing Weight Text
 * @retval None
 */
void Display_PrintWeight(uint8_t selectDisp, char *data);

/**
 * @brief Display Cooking Instruction
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param uint8_t cur_ins - Index Number of Current Instruction to be Displayed
 * @param uint8_t total_ins - Total Instructions
 * @param char *data - Pointer to Char Array containing Instruction Text
 * @retval None
 */
void Display_PrintInstruction(uint8_t selectDisp, uint8_t cur_ins, uint8_t total_ins, char *data);

/**
 * @brief Display Error Text
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param char *data - Pointer to Char Array containing Error Text
 * @retval None
 */
void Display_PrintError(uint8_t selectDisp, char *data);

/**
 * @brief Display Fry Text
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param char *data - Pointer to Char Array containing First Fry Text
 * @param char *data1 - Pointer to Char Array containing Second Fry Text
 * @retval None
 */
void Display_PrintFry(uint8_t selectDisp, char *data, char *data1);

/**
 * @brief Display BLE Symbol
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @retval None
 */
void Display_PrintBleSymbol(uint8_t selectDisp);

/**
 * @brief Invert Display Mode
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param bool Invert - Boolean variable indicating Display Invert Mode On/Off
 * @retval None
 */
void Display_Invert(uint8_t selectDisp, bool Invert);

/**
 * @brief Display Elapsed Time
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param uint32_t elapsed_time_secs - Elapsed time in seconds
 * @retval None
 */
void Display_PrintElapsedTime(uint8_t selectDisp, uint32_t elapsed_time_secs);

/**
 * @brief Display Volume Level
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @param int volumeLevel - Volume level to display
 * @retval None
 */
void Display_PrintVolume(uint8_t selectDisp, int volumeLevel);

/**
 * @brief Display Firmware Version
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @retval None
 */
void Display_PrintFirmwareVersion(uint8_t selectDisp);

/**
 * @brief Display Hardware Version
 * @param uint8_t selectDisp - DISP_IND/DISP_MAG To Select Display of Induction or Magnetron
 * @retval None
 */
void Display_PrintHardwareVersion(uint8_t selectDisp);
void drawpowerString(const char *buf, uint8_t line);
void drawMultiLineString1(const char *line1, const char *line2);
void drawMultiLineString2(const char *line1, const char *line2);
void drawMultiLineString2(uint8_t selectDisp, const char *line0, const char *line1, const char *line2);
void drawMultiLineString(uint8_t selectDisp,const char *line0, const char *line1, const char *line2);
void drawMultiLineString(uint8_t selectDisp,const String &line0, const String &line1, const String &line2);
void drawCentreString(const char *buf, uint8_t line);
void drawCentreString(const String &buf, uint8_t line);
/* END Function Prototypes */

#endif /* DISP_CONTROLLER_H */