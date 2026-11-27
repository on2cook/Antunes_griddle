/**
 ******************************************************************************
 * @file                   : New_Encoder.cpp
 * @brief                  : Implementation of functions to control the encoder.
 * @author                 : Shubham Sehrawat
 ******************************************************************************
 *
 * COPYRIGHT(c) 2024 On2Cook India Pvt. Ltd.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Includes */
#include "New_Encoder.h"
/* END Includes */
/* Private variables ---------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN PV */
int currentIndButtonState = BUTTON_UNKNOWN;
int currentMagButtonState = BUTTON_UNKNOWN;
int previousIndButtonState = BUTTON_UNKNOWN;
int previousMagButtonState = BUTTON_UNKNOWN;
static bool stirrer_blink_enabled = false;
static bool pump_blink_enabled = false;
static bool purge_blink_enabled = false;
static bool blink_state = false;
static uint32_t last_blink_time = 0;
const uint32_t BLINK_INTERVAL = 500; // 500ms blink interval
/* END Private variables */

/* External variables ---------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN EV */
extern SoftwareSerial *selectedSerial;
extern SoftwareSerial softSerialind;
extern SoftwareSerial softSerialmag;
uint8_t receivedPacket_ind[20] = {0};
uint8_t receivedPacket_mag[20] = {0};
uint16_t rx_index_ind = 0;
uint16_t rx_index_mag = 0;
/* END External variables */

/* Definitions ----------------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Definitions */
/**
 * @brief Display the stirrer status.
 * @param ON_OFF - Status to turn ON (1) or OFF (0).
 * @retval None
 */
void Drawstirrer(unsigned char ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x01, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    selectedSerial->write(data_with_crc, Command_Length + 2);
    vTaskDelay(10);
}

void Display_stirrer(unsigned char ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x01, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialind.write(data_with_crc, Command_Length + 2);
    vTaskDelay(7);
}

void Display_stirrer_mag(unsigned char ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x01, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialmag.write(data_with_crc, Command_Length + 2);
    vTaskDelay(7);
}
/**
 * @brief Display the pump status.
 * @param ON_OFF - Status to turn ON (1) or OFF (0).
 * @retval None
 */
void Display_pump(unsigned char ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x02, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialind.write(data_with_crc, Command_Length + 2);
    vTaskDelay(10);
}
void Display_pump_mag(unsigned char ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x02, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialmag.write(data_with_crc, Command_Length + 2);
    vTaskDelay(10);
}
/**
 * @brief Display the exhaust status.
 * @param ON_OFF - Status to turn ON (1) or OFF (0).
 * @retval None
 */
void Display_purge(unsigned char ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x03, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialind.write(data_with_crc, Command_Length + 2);
    vTaskDelay(10);
}

void Display_purge_mag(unsigned char ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x03, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialmag.write(data_with_crc, Command_Length + 2);
    vTaskDelay(10);
}
/**
 * @brief Display the BLE status.
 * @param ON_OFF - Status to turn ON (1) or OFF (0).
 * @retval None
 */
void Display_BLE(bool ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x04, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc,  buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialind.write(data_with_crc, Command_Length + 2);
    vTaskDelay(10);
}
void Display_BLE_1(bool ON_OFF)
{
    uint8_t buff[5] = {0x66, 0x66, 0x04, 0x01, ON_OFF};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    softSerialmag.write(data_with_crc, Command_Length + 2);
    vTaskDelay(10);
}

/**
 * @brief Display the temperature bar level.
 * @param level - Temperature bar level to set.
 * @retval None
 */
void Display_Temperature_Bar(Temprature_Bar level)
{
    uint8_t buff[5] = {0x66, 0x66, 0x05, 0x01, level};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    selectedSerial->write(data_with_crc, Command_Length + 2);
    vTaskDelay(7);
}

/**
 * @brief Display the power bar level.
 * @param level - Power bar level to set.
 * @retval None
 */
void Display_Power_Bar(Power_Bar level)
{
    uint8_t buff[5] = {0x66, 0x66, 0x06, 0x01, level};
    uint8_t Command_Length = sizeof(buff);

    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;

    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;

    selectedSerial->write(data_with_crc, Command_Length + 2);
    vTaskDelay(7);
}

/**
 * @brief Display the timer value.
 * @param Seconds - Timer value in seconds.
 * @retval None
 */
void Display_Timer(uint16_t Seconds) 
{
    uint8_t buff[6] = {0x66, 0x66, 0x07, 0x02, static_cast<uint8_t>(Seconds >> 8), static_cast<uint8_t>(Seconds)};
    uint8_t Command_Length = sizeof(buff);
    uint16_t crc = calculate_crc(buff, Command_Length);
    uint8_t crc_lsb = crc & 0xFF;
    uint8_t crc_msb = (crc >> 8) & 0xFF;
    uint8_t data_with_crc[Command_Length + 2];
    memcpy(data_with_crc, buff, Command_Length);
    data_with_crc[Command_Length] = crc_lsb;
    data_with_crc[Command_Length + 1] = crc_msb;
    selectedSerial->write(data_with_crc, Command_Length + 2);
    vTaskDelay(7);
}

/**
 * @brief Display a character string.
 * @param Display_String - The string to display.
 * @retval None
 */
void Display_Characters(const char *Display_String) { 
    const uint8_t char_count = strlen(Display_String);
    static uint8_t buff[37]; 

    // Lookup tables for commands and max chars per line
    constexpr uint8_t command_codes[] = {0x09, 0x0F, 0x1C};
    constexpr uint8_t max_chars[] = {7, 13, 20};

    uint8_t offset = 0; // Keeps track of how much has been written

    for (int i = 0; i < 3 && offset < char_count; ++i) {
        uint8_t remaining_chars = char_count - offset;
        uint8_t chars_to_write = (remaining_chars > max_chars[i]) ? max_chars[i] : remaining_chars;

        buff[0] = 0x66;
        buff[1] = 0x66;
        buff[2] = command_codes[i];
        buff[3] = max_chars[i];

        // Copy part of Display_String to this line
        memcpy(&buff[4], &Display_String[offset], chars_to_write);
        offset += chars_to_write; // Move to next section of text

        // Fill remaining space with spaces if text is shorter
        memset(&buff[4 + chars_to_write], ' ', max_chars[i] - chars_to_write);

        // Compute CRC
        uint16_t crc = calculate_crc(buff, max_chars[i] + 4);
        buff[max_chars[i] + 4] = crc & 0xFF;
        buff[max_chars[i] + 5] = (crc >> 8) & 0xFF;

        // Print the packet before sending
        Serial.print("Packet Sent: ");
        for (int j = 0; j < max_chars[i] + 6; j++) {
            Serial.printf("%02X ", buff[j]); // Print in HEX format
        }
        Serial.println();

        // Send text to the display
        selectedSerial->write(buff, max_chars[i] + 6);
        vTaskDelay(10); // Avoids flickering and misalignment
    }
}
void Display_Centered_Second_Line(const char *Display_String) {
    static uint8_t buff[37];
    
    // Constants for second line
    constexpr uint8_t command_code = 0x0F;  // Command code for second line
    constexpr uint8_t max_chars = 13;       // Max characters for second line
    
    uint8_t char_count = strlen(Display_String);
    uint8_t chars_to_write = (char_count > max_chars) ? max_chars : char_count;
    
    // Calculate padding for centering
    uint8_t total_padding = max_chars - chars_to_write;
    uint8_t left_padding = total_padding / 2;
    uint8_t right_padding = total_padding - left_padding;
    
    // Prepare buffer
    buff[0] = 0x66;           // Header byte 1
    buff[1] = 0x66;           // Header byte 2
    buff[2] = command_code;   // Command code for second line
    buff[3] = max_chars;      // Max chars in line
    
    // Fill buffer: left padding, text, right padding
    memset(&buff[4], ' ', left_padding);
    memcpy(&buff[4 + left_padding], Display_String, chars_to_write);
    memset(&buff[4 + left_padding + chars_to_write], ' ', right_padding);
    
    // Compute CRC
    uint16_t crc = calculate_crc(buff, max_chars + 4);
    buff[max_chars + 4] = crc & 0xFF;
    buff[max_chars + 5] = (crc >> 8) & 0xFF;
    
    // Print the packet before sending
    Serial.print("Packet Sent: ");
    for (int j = 0; j < max_chars + 6; j++) {
        Serial.printf("%02X ", buff[j]);
    }
    Serial.println();
    
    // Send to display
    selectedSerial->write(buff, max_chars + 6);
    vTaskDelay(10);  // Avoid flickering
}
/**
 * @brief Read the button state from the encoder.
 * @retval None
 */
void Read_Button_State_Ind() {
    while (softSerialind.available()) {
        uint8_t byteReceived = softSerialind.read();
        receivedPacket_ind[rx_index_ind++] = byteReceived;
        
        // Prevent buffer overflow
        if (rx_index_ind >= sizeof(receivedPacket_ind)) {
            rx_index_ind = 0;
        }
        
        // Look for complete button packets
        if (rx_index_ind >= 7) {
            for (int i = 0; i <= rx_index_ind - 7; i++) {
                if (receivedPacket_ind[i] == 0x66 &&
                    receivedPacket_ind[i + 1] == 0x66 &&
                    receivedPacket_ind[i + 2] == 0x2B &&
                    receivedPacket_ind[i + 3] == 0x01) {
                    
                    uint8_t buttonState = receivedPacket_ind[i + 4];
                    if (currentIndButtonState != buttonState) {
                        previousIndButtonState = currentIndButtonState;
                        currentIndButtonState = buttonState;
                    }
                    
                    // Clear processed data by shifting remaining bytes to beginning
                    int remainingBytes = rx_index_ind - (i + 7);
                    if (remainingBytes > 0) {
                        memmove(receivedPacket_ind, receivedPacket_ind + i + 7, remainingBytes);
                        rx_index_ind = remainingBytes;
                    } else {
                        rx_index_ind = 0;
                    }
                    
                    break;
                }
            }
            
            // If no packet found, discard oldest byte to avoid buffer filling
            if (rx_index_ind >= sizeof(receivedPacket_ind) - 10) {
                memmove(receivedPacket_ind, receivedPacket_ind + 1, rx_index_ind - 1);
                rx_index_ind--;
            }
        }
    }
}

void Read_Button_State_Mag() {
    while (softSerialmag.available()) {
        uint8_t byteReceived = softSerialmag.read();
        receivedPacket_mag[rx_index_mag++] = byteReceived;
        
        // Prevent buffer overflow
        if (rx_index_mag >= sizeof(receivedPacket_mag)) {
            rx_index_mag = 0;
        }
        
        // Look for complete button packets
        if (rx_index_mag >= 7) {
            for (int i = 0; i <= rx_index_mag - 7; i++) {
                if (receivedPacket_mag[i] == 0x66 &&
                    receivedPacket_mag[i + 1] == 0x66 &&
                    receivedPacket_mag[i + 2] == 0x2B &&
                    receivedPacket_mag[i + 3] == 0x01) {
                    
                    uint8_t buttonState = receivedPacket_mag[i + 4];
                    if (currentMagButtonState != buttonState) {
                        previousMagButtonState = currentMagButtonState;
                        currentMagButtonState = buttonState;
                    }
                    
                    // Clear processed data by shifting remaining bytes to beginning
                    int remainingBytes = rx_index_mag - (i + 7);
                    if (remainingBytes > 0) {
                        memmove(receivedPacket_mag, receivedPacket_mag + i + 7, remainingBytes);
                        rx_index_mag = remainingBytes;
                    } else {
                        rx_index_mag = 0;
                    }
                    
                    break;
                }
            }
            
            // If no packet found, discard oldest byte to avoid buffer filling
            if (rx_index_mag >= sizeof(receivedPacket_mag) - 10) {
                memmove(receivedPacket_mag, receivedPacket_mag + 1, rx_index_mag - 1);
                rx_index_mag--;
            }
        }
    }
}
/**
 * @brief Calculates the CRC-16 checksum using polynomial 0xA001.
 * @param data - Pointer to the data buffer.
 * @param length - Length of the data buffer.
 * @retval The calculated CRC-16 checksum.
 */
uint16_t calculate_crc(uint8_t *data, uint8_t length)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= (data[i]);
        for (uint8_t j = 0; j < 8; ++j)
        {
            if (crc & 0x0001)
            {
                crc = (crc >> 1) ^ 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* END Definitions */