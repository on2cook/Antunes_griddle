/**
 ******************************************************************************
 * @file                   : Disp_Controller.h
 * @brief                  : Display control and communication handling.
 * @author                 : Zeel
 ******************************************************************************
 *
 * COPYRIGHT(c) 2024 On2Cook India Pvt. Ltd.
 *
 ******************************************************************************
 */

#ifndef __DISP_CONTROLLER_H
#define __DISP_CONTROLLER_H

/* Includes ------------------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Includes */
#include <Arduino.h>
#include "pins.h"
#include "Disp_Controller.h"
//  #define USE_OLDENCODER  // Comment this line to use the new encoder implementation
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH1106.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Fonts/FreeSerif9pt7b.h>
#include <Fonts/FreeMono9pt7b.h>
#include <SoftwareSerial.h>
#include "Encoder_Controller.h" // Assuming this provides softSerialind/softSerialmag
/* END Includes */

/* Private variables ---------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN PV */
Adafruit_SH1106 display(OLED_SDA, OLED_SCL);
SoftwareSerial *selectedSerial = nullptr;
/* END Private variables */

/* External variables ---------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN EV */
extern float oil_temp;
extern float coil_temp; // Added from old encoder version
extern char Pan_type[10];
extern bool BLE_Connected;
extern uint8_t Mag_Power, Ind_Power;
extern bool flag_StirrerOn, flag_PumpOn, dispstirrer;
extern bool wait_time, warm_time;
extern bool flag_FryInMode;
extern volatile uint8_t update_data;
extern char FW_version[];
extern char Date_code[];

#ifndef USE_OLDENCODER
extern SoftwareSerial softSerialind;
extern SoftwareSerial softSerialmag;
#endif
/* END External variables */

/* Definitions and Enums -----------------------------------------------------------------------------------------------------------------------------------------*/
enum MagErrors
{
    MagError_OK,
    MagError_LEFT_ADJ,
    MagError_CENTER_ADJ,
    MagError_RIGHT_ADJ,
    MagError_ALIGNMENT,
    MagError_LID_OPEN,
    MagError_NOPAN
};
/**
 * @brief Displays a recipe name
 * @param selectDisp: Display type
 * @param data: The recipe string to be displayed
 * @retval None
 */
enum DisplayCmd
{
    CMD_TEXT_LINE0 = 0x09,
    CMD_TEXT_LINE1 = 0x1C,
    CMD_TEXT_LINE2 = 0x0F
};
/* Structures ----------------------------------------------------------------*/
struct DisplayLineConfig
{
    DisplayCmd cmd;
    uint8_t max_chars;
};
static uint8_t packet_buffer[64];
static void send_command(DisplayCmd cmd, uint8_t payload_len, const uint8_t *payload, bool to_both = false)
{
    uint8_t header[4] = {0x66, 0x66, static_cast<uint8_t>(cmd), payload_len};
    size_t total_len = 4 + payload_len;

    memcpy(packet_buffer, header, 4);
    if (payload && payload_len > 0)
        memcpy(packet_buffer + 4, payload, payload_len);

    uint16_t crc = calculate_crc(packet_buffer, total_len);
    packet_buffer[total_len] = crc & 0xFF;
    packet_buffer[total_len + 1] = (crc >> 8) & 0xFF;

    size_t send_len = total_len + 2;

    if (to_both)
    {
        vTaskDelay(pdMS_TO_TICKS(7));
        softSerialind.write(packet_buffer, send_len);
        vTaskDelay(pdMS_TO_TICKS(7));
        softSerialmag.write(packet_buffer, send_len);
        vTaskDelay(pdMS_TO_TICKS(7)); // ← one delay instead of two
    }
    else
    {
        selectedSerial->write(packet_buffer, send_len);
        vTaskDelay(pdMS_TO_TICKS(7));
    }
}
// Line configs
static const DisplayLineConfig lineConfigs[3] = {
    {CMD_TEXT_LINE0, 7},
    {CMD_TEXT_LINE1, 13},
    {CMD_TEXT_LINE2, 13}};

/* Function prototypes ---------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN FP */
void Display_SelectDisplay(uint8_t selectDisp);
void Display_PrintMenu(uint8_t selectDisp, char *data);
void Display_PrintMenu(uint8_t selectDisp, String data);
void Display_PrintTimeMin(uint8_t selectDisp, uint32_t time_secs);
void Display_PrintPower(uint8_t selectDisp, uint8_t power);
void Display_PrintRecipe(uint8_t selectDisp, char *data);
void Display_PrintIngredient(uint8_t selectDisp, uint8_t cur_ing, uint8_t total_ing, char *data);
void Display_PrintWeight(uint8_t selectDisp, char *data);
void Display_PrintInstruction(uint8_t selectDisp, uint8_t cur_ins, uint8_t total_ins, char *data);
void Display_PrintError(uint8_t selectDisp, char *data);
void Display_PrintVolume(uint8_t selectDisp, int volumeLevel);
void Display_PrintFirmwareVersion(uint8_t selectDisp);
void Display_PrintHardwareVersion(uint8_t selectDisp);
void Display_PrintFry(uint8_t selectDisp, char *data, char *data1);
void Display_PrintBleSymbol(uint8_t selectDisp);
void Display_Invert(uint8_t selectDisp, bool Invert);

void secondsToHMS(uint32_t seconds, uint16_t *h, uint16_t *m, uint16_t *s);
void drawBle();
void drawPower(uint8_t selectDisp);
void drawStirrer_ind();
void drawStirrer_mag();
void drawwaitTime();
void drawPump();

#ifdef USE_OLDENCODER
void Display_PrintElapsedTime(uint8_t selectDisp, uint32_t elapsed_time_secs);
void drawCentreString(const String &buf, int x, int y);
void drawCentreString(const char *buf, int x, int y);
#else

#endif
/* END Function prototypes */

/* Function Definitions -------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Definitions */

/**
 * @brief Initialize Both OLED Displays
 * @param None
 * @retval None
 */
void Init_Displays()
{
#ifdef USE_OLDENCODER
    display.begin(SH1106_SWITCHCAPVCC, 0x3c);
    display.begin(SH1106_SWITCHCAPVCC, 0x3d);
    Wire.setClock(400000);
    Display_SelectDisplay(DISP_IND);
    display.setFont(&FreeMono9pt7b);
    display.setTextSize(1);
    display.setTextColor(WHITE);
    Display_SelectDisplay(DISP_MAG);
    display.setTextSize(1);
    display.setTextColor(WHITE);
#else
    Wire.begin(OLED_SDA, OLED_SCL); // Ensure correct pins are used
    Wire.setClock(400000);
    // No initialization needed for new encoder (handled by Encoder_Controller)
#endif
}

/**
 * @brief Selects the display based on the given display type
 * @param selectDisp: Display type (DISP_IND or DISP_MAG)
 * @retval None
 */
void Display_SelectDisplay(uint8_t selectDisp)
{
    if (selectDisp == DISP_IND)
    {
        display.changeAddr(0x3c);
    }
    else if (selectDisp == DISP_MAG)
    {
        display.changeAddr(0x3d);
    }
    switch (selectDisp)
    {
    case DISP_MAG:
        selectedSerial = &softSerialmag;
        break;
    case DISP_IND:
        selectedSerial = &softSerialind;
        break;
    default:
        selectedSerial = nullptr;
        break;
    }
}

/**
 * @brief Prints a menu on the selected display
 * @param selectDisp: Display type (DISP_IND or DISP_MAG)
 * @param data: char array containing text to be printed
 * @retval None
 */
void Display_PrintMenu(uint8_t selectDisp, char *data)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    drawCentreString(data, 32, 37);
    drawBle();
    display.display();
#else
    drawMultiLineString(selectDisp, nullptr, nullptr, data);
    drawBle();
#endif
}

/**
 * @brief Displays a menu on the screen
 * @param selectDisp: Display type (DISP_IND or DISP_MAG)
 * @param data: String variable containing text to be printed
 * @retval None
 */
void Display_PrintMenu(uint8_t selectDisp, String data)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    if (strcmp(data.c_str(), "Start") == 0)
    {
        display.setTextSize(2);
        drawCentreString(data, 32, 37);
    }
    else if (strcmp(data.c_str(), "Version Information") == 0)
    {
        display.setTextSize(1);
        display.setCursor(32, 20);
        display.print("Version");
        display.setCursor(3, 40);
        display.print("Information");
    }
    else
    {
        display.setTextSize(1);
        drawCentreString(data, 32, 37);
    }
    drawBle();
    display.display();
#else
    drawMultiLineString(selectDisp, String(), String(), data);
    drawBle();
#endif
}

/**
 * @brief Displays time in hours, minutes, and seconds
 * @param selectDisp: Display type
 * @param time_secs: The time in seconds to display
 * @retval None
 */
void Display_PrintTimeMin(uint8_t selectDisp, uint32_t time_secs)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    uint16_t hour, min, sec;
    char data[20] = "";
    secondsToHMS(time_secs, &hour, &min, &sec);
    if (hour >= 1)
    {
        display.setTextSize(1);
        sprintf(data, "%01d:%02d:%02d", hour, min, sec);
        drawCentreString(data, 32, 37);
    }
#ifdef FRYING_DEVICE
    else
    {
        display.setTextSize(1);
        sprintf(data, "%02d:%02d", min, sec);
        drawCentreString(data, 32, 27);
    }
#else
    else
    {
        display.setTextSize(2);
        sprintf(data, "%02d:%02d", min, sec);
        drawCentreString(data, 32, 37);
    }
#endif
    drawBle();
    display.setTextSize(1);
    drawPower(selectDisp);
    if (wait_time == 0 || warm_time == 0)
    {
        drawwaitTime();
    }
    else
    {
        drawStirrer();
    }
    drawPump();
#ifdef FRYING_DEVICE
    if (flag_FryInMode)
    {
        display.setTextSize(1);
        if (oil_temp > 0)
        {
            display.setCursor(0, 44);
            sprintf(data, "OT-%d/180", (uint16_t)oil_temp);
            display.print(data);
            display.setCursor(0, 64);
            sprintf(data, "PT-%d", (uint16_t)coil_temp);
            display.print(data);
        }
        else
        {
            display.setCursor(0, 34);
            sprintf(data, "ERROR");
            display.print(data);
        }
    }
#endif
    display.display();
#else
    Display_SelectDisplay(selectDisp);
    Display_Timer(time_secs); // Assuming Display_Timer is defined elsewhere
    drawBle();
    drawPower(selectDisp);
    if (wait_time == 0 || warm_time == 0)
    {
        drawwaitTime();
    }
    else
    {
        if (selectDisp == DISP_IND && flag_StirrerOn)
        {
            drawStirrer_ind();
        }
        else if (selectDisp == DISP_MAG && dispstirrer)
        {
            drawStirrer_mag();
        }
        drawPump();
    }
#endif
}

/**
 * @brief Prints power level on the selected display
 * @param selectDisp: Display type
 * @param power: Power level to display
 * @retval None
 */
void Display_PrintPower(uint8_t selectDisp, uint8_t power)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(2);
    char data[20] = "";
    sprintf(data, "%02d%%", power);
    drawCentreString(data, 32, 37);
    drawBle();
    display.display();
#else
    Display_SelectDisplay(selectDisp);
    if (selectDisp == DISP_IND && power > 0)
    {
        // char powerbuf[10] = "";
        // sprintf(powerbuf, "%d", power);
        // drawpowerString(powerbuf, 0);
        Display_Power_Bar(static_cast<Power_Bar>(power / 10));
    }
    else if (selectDisp == DISP_MAG && power > 0)
    {
        // char powerbuf[10] = "";
        // sprintf(powerbuf, "%d", power);
        // drawpowerString(powerbuf, 0);
        Display_Power_Bar(static_cast<Power_Bar>(power / 10));
    }
    else if ((selectDisp == DISP_MAG || selectDisp == DISP_IND) && power == 0)
    {
        //  char powerbuf[10] = "";
        // sprintf(powerbuf, "");
        // drawpowerString(powerbuf, 0); // Clear the first line when power is zero
        Display_Power_Bar(static_cast<Power_Bar>(power / 10));
    }
    drawBle();
#endif
}

void Display_PrintRecipe(uint8_t selectDisp, char *data)
{

    char line1[14];
    char line2[14];

    memset(line1, ' ', 13);
    memset(line2, ' ', 13);
    line1[13] = '\0';
    line2[13] = '\0';

    size_t dataLen = strlen(data);

    if (dataLen == 0)
    {
        drawMultiLineString1(line1, line2);
        return;
    }

    line1[0] = ' ';
    size_t line1_data_len = (dataLen > 12) ? 12 : dataLen;
    memcpy(line1 + 1, data, line1_data_len);

    if (dataLen > 12)
    {
        size_t line2_data_len = dataLen - 12;
        if (line2_data_len > 13)
            line2_data_len = 13;
        memcpy(line2, data + 12, line2_data_len);
    }

    drawMultiLineString1(line2, line1);
}

void drawMultiLineString1(const char *line1, const char *line2)
{
    uint8_t text_buf1[13], text_buf2[13];

    // Copy line1 (13 characters)
    memset(text_buf1, ' ', 13);
    if (line1)
    {
        size_t len1 = strlen(line1);
        if (len1 > 13)
            len1 = 13;
        memcpy(text_buf1, line1, len1);
    }

    // Copy line2 (13 characters)
    memset(text_buf2, ' ', 13);
    if (line2)
    {
        size_t len2 = strlen(line2);
        if (len2 > 13)
            len2 = 13;
        memcpy(text_buf2, line2, len2);
    }

    // Send to display
    send_command(CMD_TEXT_LINE1, 13, text_buf1, true);
    send_command(CMD_TEXT_LINE2, 13, text_buf2, true);
}

/**
 * @brief Displays the current ingredient and total ingredients
 * @param selectDisp: Display type
 * @param cur_ing: The current ingredient number
 * @param total_ing: The total number of ingredients
 * @param data: The ingredient string to be displayed
 * @retval None
 */
void Display_PrintIngredient(uint8_t selectDisp, uint8_t cur_ing, uint8_t total_ing, char *data)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    char ingbufno[10] = "";
    sprintf(ingbufno, "%d/%d", cur_ing, total_ing);
    drawCentreString(ingbufno, 0, 12);
    drawCentreString(data, 32, 37);
    drawBle();
    display.display();
#else
    Display_SelectDisplay(selectDisp);
    char ingbufno[10] = "";
    sprintf(ingbufno, "%d", cur_ing);
    drawMultiLineString(selectDisp, ingbufno, "", data);
    drawBle();
#endif
}

/**
 * @brief Displays weight data
 * @param selectDisp: Display type
 * @param data: The weight string to be displayed
 * @retval None
 */
void Display_PrintWeight(uint8_t selectDisp, char *data)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    drawCentreString(data, 32, 37);
    drawBle();
    display.display();
#else
    Display_SelectDisplay(selectDisp);
    drawCentreString(data, 1);
    drawBle();
#endif
}

/**
 * @brief Displays instructions with step information
 * @param selectDisp: Display type
 * @param cur_ins: The current instruction step
 * @param total_ins: The total number of steps
 * @param data: The instruction string to be displayed
 * @retval None
 */
void Display_PrintInstruction(uint8_t selectDisp, uint8_t cur_ins, uint8_t total_ins, char *data)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    char insbufno[10] = "";
    sprintf(insbufno, "%d/%d", cur_ins, total_ins);
    drawCentreString(insbufno, 0, 12);
    drawCentreString(data, 32, 37);
    drawBle();
    display.display();
#else
    Display_SelectDisplay(selectDisp);
    char insbufno[10] = "";
    sprintf(insbufno, "%d", cur_ins);
    drawMultiLineString(selectDisp, insbufno, "", data);
    drawBle();
#endif
}

/**
 * @brief Displays error messages
 * @param selectDisp: Display type
 * @param data: The error string to be displayed
 * @retval None
 */
void Display_PrintError(uint8_t selectDisp, char *data)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    drawCentreString("Error", 32, 15);
    drawCentreString(data, 32, 37);
    drawBle();
    display.display();
#else
    drawMultiLineString(selectDisp, nullptr, data, "Error");
    drawBle();
#endif
}

/**
 * @brief Displays volume level
 * @param selectDisp: Display type
 * @param volumeLevel: The volume level to display (0-10)
 * @retval None
 */
void Display_PrintVolume(uint8_t selectDisp, int volumeLevel)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    char volumeText[15];
    snprintf(volumeText, sizeof(volumeText), "Volume - %d", volumeLevel);
    drawCentreString(volumeText, 32, 25);
    int barWidth = map(volumeLevel, 0, 10, 0, 64);
    int barHeight = 8;
    int barX = 32;
    int barY = 40;
    display.drawRect(barX, barY, 64, barHeight, WHITE);
    display.fillRect(barX, barY, barWidth, barHeight, WHITE);
    drawBle();
    display.display();
#else
    Display_SelectDisplay(selectDisp);
    char volumeText[15];
    snprintf(volumeText, sizeof(volumeText), "Volume-%d", volumeLevel);
    drawCentreString(volumeText, 1);
    drawBle();
#endif
}

/**
 * @brief Displays the firmware version
 * @param selectDisp: Display type
 * @retval None
 */
void Display_PrintFirmwareVersion(uint8_t selectDisp)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(12, 20);
    display.print("SW Version");
    display.setCursor(2, 40);
    display.print(FW_version);
    drawBle();
    display.display();
#else
    drawMultiLineString(selectDisp, nullptr,"BATCH 4",FW_version);
    drawBle();
#endif
}

/**
 * @brief Displays the hardware version
 * @param selectDisp: Display type
 * @retval None
 */
void Display_PrintHardwareVersion(uint8_t selectDisp)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(12, 20);
    display.print("HW Version");
    display.setCursor(27, 40);
    display.print("Batch 4");
    drawBle();
    display.display();
#else
    drawMultiLineString(selectDisp, "", "Batch 4", "");
    drawBle();
#endif
}

/**
 * @brief Displays fry instructions with multiple lines
 * @param selectDisp: Display type
 * @param data: The first instruction line
 * @param data1: The second instruction line
 * @retval None
 */
void Display_PrintFry(uint8_t selectDisp, char *data, char *data1)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    display.setTextSize(1);
    drawCentreString("Rotate to", 32, 15);
    drawCentreString(data, 32, 37);
    drawCentreString(data1, 32, 60);
    drawBle();
    display.display();
#else
    drawMultiLineString(selectDisp, data, data1, "Rotate to");
    drawBle();
#endif
}

/**
 * @brief Converts seconds to hours, minutes, and seconds
 * @param seconds: The total seconds to be converted
 * @param h: Pointer to the hours
 * @param m: Pointer to the minutes
 * @param s: Pointer to the seconds
 * @retval None
 */
void secondsToHMS(uint32_t seconds, uint16_t *h, uint16_t *m, uint16_t *s)
{
    uint32_t t = seconds;
    *s = (uint16_t)(t % 60);
    t = ((t - *s) / 60);
    *m = t % 60;
    t = (t - *m) / 60;
    *h = t;
}

/**
 * @brief Draws the Bluetooth symbol
 * @retval None
 */
void drawBle()
{
    static bool lastBleConnectedState = false;
    if (BLE_Connected != lastBleConnectedState)
    {
        lastBleConnectedState = BLE_Connected;
        Display_BLE(BLE_Connected);   // Assuming Display_BLE is defined elsewher
        Display_BLE_1(BLE_Connected); // Assuming Display_BLE_1 is defined elsewhere
    }
}

/**
 * @brief Displays power level
 * @param selectDisp: Display type
 * @retval None
 */
void drawPower(uint8_t selectDisp)
{
#ifdef USE_OLDENCODER
    display.setCursor(0, 10);
    if (selectDisp == DISP_MAG)
    {
        display.print(Mag_Power);
    }
    else
    {
        display.print(Ind_Power);
    }
#else
    Display_SelectDisplay(selectDisp);
    if (selectDisp == DISP_IND && Ind_Power > 0)
    {
        // char powerbuf[10] = "";
        // sprintf(powerbuf, "%d", Ind_Power);
        // drawpowerString(Ind_Power, 0);
        Display_Power_Bar(static_cast<Power_Bar>(Ind_Power / 10));
    }
    else if (selectDisp == DISP_MAG && Mag_Power > 0)
    {
        // char powerbuf[10] = "";
        // sprintf(powerbuf, "%d", Mag_Power);
        // drawpowerString(powerbuf, 0);
        Display_Power_Bar(static_cast<Power_Bar>(Mag_Power / 10));
    }
    else if (selectDisp == DISP_IND && Ind_Power == 0)
    {
        //  char powerbuf[10] = "";
        // sprintf(powerbuf, "");
        // drawpowerString(powerbuf, 0); // Clear the first line when power is zero
        Display_Power_Bar(static_cast<Power_Bar>(Ind_Power / 10));
    }
    else if ((selectDisp == DISP_MAG && Mag_Power == 0))
    {
        //  char powerbuf[10] = "";
        // sprintf(powerbuf, "");
        // drawpowerString(powerbuf, 0); // Clear the first line when power is zero
        Display_Power_Bar(static_cast<Power_Bar>(Mag_Power / 10));
    }
#endif
}

/**
 * @brief Displays the stirrer status
 * @retval None
 */
void drawStirrer_ind()
{
    static bool lastStirrerState = false;
    bool currentStirrerState = (flag_StirrerOn && dispstirrer);

    if (currentStirrerState != lastStirrerState)
    {
        lastStirrerState = currentStirrerState;
#ifdef USE_OLDENCODER
        display.setCursor(64, 10);
        display.print(currentStirrerState ? "S" : " ");
#else
        Drawstirrer(currentStirrerState);
#endif
    }
}
void drawStirrer_mag()
{
    static bool lastStirrerState = false;
    bool currentStirrerState = (flag_StirrerOn && dispstirrer);

    if (currentStirrerState != lastStirrerState)
    {
        lastStirrerState = currentStirrerState;
#ifdef USE_OLDENCODER
        display.setCursor(64, 10);
        display.print(currentStirrerState ? "S" : " ");
#else
        Display_stirrer(currentStirrerState); // Assuming Display_stirrer is defined elsewhere
        Display_stirrer_mag(currentStirrerState);
#endif
    }
}
/**
 * @brief Displays the pump status
 * @retval None
 */
void drawPump()
{
    static bool lastPumpState = false;

    if (flag_PumpOn != lastPumpState)
    {
        lastPumpState = flag_PumpOn;
#ifdef USE_OLDENCODER
        display.setCursor(84, 10);
        display.print(flag_PumpOn ? "P" : " ");
#else
        Display_pump(flag_PumpOn); // Assuming Display_pump is defined elsewhere
        Display_pump_mag(flag_PumpOn);
#endif
    }
}

/**
 * @brief Displays wait or warm-up time indicators
 * @retval None
 */
void drawwaitTime()
{
    static uint8_t lastWaitState = 1;
    uint8_t currentState = wait_time == 0 ? 0 : (warm_time == 0 ? 2 : 1);

    if (currentState != lastWaitState)
    {
        lastWaitState = currentState;
#ifdef USE_OLDENCODER
        display.setCursor(64, 10);
        if (wait_time == 0)
        {
            display.print("W");
        }
        else if (warm_time == 0)
        {
            display.print("K");
        }
        else
        {
            display.print(" ");
        }
#else
        if (wait_time == 0)
        {
            // drawCentreString("Wait", 0);
        }
        else if (warm_time == 0)
        {
            // drawCentreString("warm", 0);
        }
        else
        {
            drawCentreString(" ", 0);
        }
#endif
    }
}

#ifdef USE_OLDENCODER
/**
 * @brief Displays elapsed time
 * @param selectDisp: Display type
 * @param elapsed_time_secs: Elapsed time in seconds
 * @retval None
 */
void Display_PrintElapsedTime(uint8_t selectDisp, uint32_t elapsed_time_secs)
{
    Display_SelectDisplay(selectDisp);
    display.clearDisplay();
    uint16_t hour, min, sec;
    char timeStr[20] = "";
    secondsToHMS(elapsed_time_secs, &hour, &min, &sec);
    if (hour >= 1)
    {
        sprintf(timeStr, "%01d:%02d:%02d", hour, min, sec);
        display.setTextSize(1);
    }
    else
    {
        sprintf(timeStr, "%02d:%02d", min, sec);
        display.setTextSize(2);
    }
    drawCentreString(timeStr, 32, 37);
    drawBle();
    display.setTextSize(1);
    drawPower(selectDisp);
    drawStirrer();
    drawPump();
    drawwaitTime();
    display.display();
}

/**
 * @brief Draws a centered string on the display
 * @param buf: The string to be displayed
 * @param x: X-coordinate
 * @param y: Y-coordinate
 * @retval None
 */
void drawCentreString(const String &buf, int x, int y)
{
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(buf, x, y, &x1, &y1, &w, &h);
    int16_t Offset = (SH1106_LCDWIDTH - w) / 2;
    display.setCursor(Offset, y);
    display.print(buf);
}

/**
 * @brief Draws a centered string on the display
 * @param buf: The char array to be displayed
 * @param x: X-coordinate
 * @param y: Y-coordinate
 * @retval None
 */
void drawCentreString(const char *buf, int x, int y)
{
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(buf, x, y, &x1, &y1, &w, &h);
    int16_t Offset = (SH1106_LCDWIDTH - w) / 2;
    display.setCursor(Offset, y);
    display.print(buf);
}
#else
void drawpowerString(const char *buf, uint8_t line)
{
    if (line > 2)
        return;

    const uint8_t char_count = strlen(buf);
    static uint8_t buff[37];
    constexpr uint8_t command_codes[] = {0x09, 0x0F, 0x1C};
    constexpr uint8_t max_chars[] = {7, 13, 13};

    uint8_t max_chars_line = max_chars[line];
    uint8_t command = command_codes[line];

    buff[0] = 0x66;           // Start byte 1
    buff[1] = 0x66;           // Start byte 2
    buff[2] = command;        // Command code
    buff[3] = max_chars_line; // Maximum length

    // Clear the text portion of the buffer with spaces
    memset(&buff[4], ' ', max_chars_line);

    // Process the input string for the specified line
    uint8_t start_pos = (max_chars_line > char_count) ? (max_chars_line - char_count) / 2 : 0;
    uint8_t chars_to_write = (char_count > max_chars_line) ? max_chars_line : char_count;
    memcpy(&buff[4 + start_pos], buf, chars_to_write);

    // Calculate and append CRC
    uint16_t crc = calculate_crc(buff, max_chars_line + 4); // Assuming calculate_crc is defined
    buff[max_chars_line + 4] = crc & 0xFF;                  // Low byte
    buff[max_chars_line + 5] = (crc >> 8) & 0xFF;           // High byte

    // Send buffer over serial
    selectedSerial->write(buff, max_chars_line + 6);
    vTaskDelay(10); // Delay to ensure display processes the command
}
/**
 * @brief Draws a centered string on the display at a specific line
 * @param buf: The string to be displayed
 * @param line: The line number (0-2)
 * @retval None
 */
void drawCentreString(const char *buf, uint8_t line)
{
    const uint8_t char_count = strlen(buf);
    static uint8_t buff[37];
    constexpr uint8_t command_codes[] = {0x09, 0x0F, 0x1C};
    constexpr uint8_t max_chars[] = {7, 13, 13};

    if (line > 2)
        return;

    for (uint8_t current_line = 0; current_line < 3; current_line++)
    {
        uint8_t max_chars_line = max_chars[current_line];
        uint8_t command = command_codes[current_line];

        buff[0] = 0x66;
        buff[1] = 0x66;
        buff[2] = command;
        buff[3] = max_chars_line;

        memset(&buff[4], ' ', max_chars_line);

        if (current_line == line)
        {
            uint8_t start_pos = (max_chars_line > char_count) ? (max_chars_line - char_count) / 2 : 0;
            start_pos++;
            uint8_t chars_to_write = (char_count > max_chars_line) ? max_chars_line : char_count;
            memcpy(&buff[4 + start_pos], buf, chars_to_write);
        }

        uint16_t crc = calculate_crc(buff, max_chars_line + 4); // Assuming calculate_crc is defined
        buff[max_chars_line + 4] = crc & 0xFF;
        buff[max_chars_line + 5] = (crc >> 8) & 0xFF;

        selectedSerial->write(buff, max_chars_line + 6);
        vTaskDelay(10);
    }
}

/**
 * @brief Overloaded function to draw a centered string (String version)
 * @param buf: The String to be displayed
 * @param line: The line number (0-2)
 * @retval None
 */
void drawCentreString(const String &buf, uint8_t line)
{
    drawCentreString(buf.c_str(), line);
}

/**
 * @brief Draws multiple strings on different lines, automatically centered
 * @param line0: String for line 0 (nullptr if not used)
 * @param line1: String for line 1 (nullptr if not used)
 * @param line2: String for line 2 (nullptr if not used)
 * @retval None
 */

void drawMultiLineString2(const char *line1, const char *line2)

{

    static uint8_t buff[19]; // Buffer for command, text, and CRC (4 + 13 + 2)

    constexpr uint8_t command_codes[] = {0x1C, 0x0F}; // Command codes for lines 2 and 3

    constexpr uint8_t max_chars[] = {13, 13}; // Maximum characters per line

    const char *lines[] = {line1, line2}; // Array of input strings

    //   softSerialmag.write(clear_packet_line1, 19);

    //    vTaskDelay(10);

    //  softSerialmag.write(clear_packet_line2, 19);

    //   vTaskDelay(10);

    for (uint8_t i = 0; i < 2; i++)

    {

        uint8_t maxLen = max_chars[i];

        uint8_t command = command_codes[i];

        // Initialize buffer with command prefix

        buff[0] = 0x66; // Start byte 1

        buff[1] = 0x66; // Start byte 2

        buff[2] = command; // Command code

        buff[3] = maxLen; // Maximum length

        // Process the input string for the current line

        const char *str = lines[i];

        if (str && *str)

        {

            size_t len = strlen(str);

            while (len > 0 && (str[len - 1] == ' ' || str[len - 1] == '\n' || str[len - 1] == '\r'))

            {

                len--;
            }

            size_t chars_to_write = (len > maxLen) ? maxLen : len;

            uint8_t start_pos = (maxLen > chars_to_write) ? (maxLen - chars_to_write) / 2 : 0;

            // Copy the actual string

            memcpy(&buff[4 + start_pos], str, chars_to_write);

            // Pad before string (optional: usually already zero or space)

            for (uint8_t j = 0; j < start_pos; ++j)

            {

                buff[4 + j] = ' ';
            }

            // Pad after string

            uint8_t end_pos = start_pos + chars_to_write;

            for (uint8_t j = end_pos; j < maxLen; ++j)

            {

                buff[4 + j] = ' ';
            }

            //  Serial.printf("%s\n",buff);
        }

        else

        {

            // String is empty or null → pad entire text area

            memset(&buff[4], ' ', maxLen);
        }

        // Calculate and append CRC

        uint16_t crc = calculate_crc(buff, maxLen + 4);

        buff[maxLen + 4] = crc & 0xFF; // Low byte

        buff[maxLen + 5] = (crc >> 8) & 0xFF; // High byte

        // // Send to both knobs

        vTaskDelay(7);

        softSerialmag.write(buff, maxLen + 6);

        vTaskDelay(7);

        softSerialind.write(buff, maxLen + 6);

        vTaskDelay(7); // Delay to ensure display processes the command
    }
}

void drawMultiLineString(uint8_t selectDisp, const char *line0, const char *line1, const char *line2)

{

    Display_SelectDisplay(selectDisp);

    static uint8_t buff[37]; // Buffer for command, text, and CRC

    constexpr uint8_t command_codes[] = {0x09, 0x1C, 0x0F}; // Command codes for lines

    constexpr uint8_t max_chars[] = {7, 13, 13}; // Maximum characters per line

    const char *lines[] = {line0, line1, line2}; // Array of input strings

    for (uint8_t i = 0; i < 3; i++)

    {

        uint8_t maxLen = max_chars[i];

        uint8_t command = command_codes[i];

        // Initialize buffer with command prefix

        buff[0] = 0x66; // Start byte 1

        buff[1] = 0x66; // Start byte 2

        buff[2] = command; // Command code

        buff[3] = maxLen; // Maximum length

        // Clear the text portion of the buffer with spaces

        memset(&buff[4], ' ', maxLen);

        // Process the input string for the current line

        const char *str = lines[i];

        if (str && *str)

        { // Check for non-null and non-empty string

            // Calculate effective string length, trimming trailing spaces, newlines, or carriage returns

            size_t len = strlen(str);

            while (len > 0 && (str[len - 1] == ' ' || str[len - 1] == '\n' || str[len - 1] == '\r'))

            {

                len--;
            }

            // Determine characters to write (cap at maxLen)

            size_t chars_to_write = (len > maxLen) ? maxLen : len;

            // Calculate start position for center alignment

            uint8_t start_pos = (maxLen > chars_to_write) ? (maxLen - chars_to_write) / 2 : 0;

            start_pos++;

            // Copy string to centered position

            memcpy(&buff[4 + start_pos], str, chars_to_write);
        }

        // Calculate and append CRC

        uint16_t crc = calculate_crc(buff, maxLen + 4);

        buff[maxLen + 4] = crc & 0xFF; // Low byte

        buff[maxLen + 5] = (crc >> 8) & 0xFF; // High byte

        // Send buffer over serial

        selectedSerial->write(buff, maxLen + 6);

        vTaskDelay(7); // Delay to ensure display processes the command
    }
}

/**

 * @brief Overloaded function to draw multiple strings (String version)

 */

void drawMultiLineString(uint8_t selectDisp, const String &line0, const String &line1, const String &line2)

{

    drawMultiLineString(selectDisp, line0.c_str(), line1.c_str(), line2.c_str());
}

#endif

/**

 * @brief Displays the BLE symbol

 * @param selectDisp: Display type

 * @retval None

 */

void Display_PrintBleSymbol(uint8_t selectDisp)

{

    Display_SelectDisplay(selectDisp);

    drawBle();

#ifdef USE_OLDENCODER

    display.display();

#endif
}

/**
 * @brief Inverts the display colors
 * @param selectDisp: Display type
 * @param Invert: Boolean to determine if the display should be inverted
 * @retval None
 */
void Display_Invert(uint8_t selectDisp, bool Invert)
{
#ifdef USE_OLDENCODER
    Display_SelectDisplay(selectDisp);
    display.invertDisplay(Invert ? 1 : 0);
#endif
}

/* END Definitions */

#endif /* __DISP_CONTROLLER_H */