#include "Debug.h"
extern const int Channel, Channel1, Channel2, Channel3;

//#define FRYING_DEVICE    1
// #define POGO_PIN_USED    1
//#define DUBAI_DEVICE     1
//#define WAIT_TIME        1
//#define Beep             1
//#define HW_VERSION_9_9_3 
//#define LIDClose_Voice    1  
// #define INDUCTION_POWER  1
#define VOLTAGE_CHECK    1
extern bool useSDCard;
#define HW_VERSION_9_9_3M
#define DEBUG_ENABLE    1
//Pins for OLED                         //ESP32
#define OLED_SDA 1 // 21
#define OLED_SCL 2 // 22

// encoder Pins  IND
#define ENCIND_A 15 // 13
#define ENCIND_B 16 // 12

// MAG
#define ENCMAG_A 38 // 32
#define ENCMAG_B 37 // 33

// Pins For Buttons On Encoder
#define BUTTON_IND 14 // 18
#define BUTTON_MAG 21 // 19

// Pins for Output Audio
#define I2S_DOUT 8  // 27
#define I2S_BCLK 18 // 25
#define I2S_LRC 17  // 26

// Pins Pogo Pins
#define POGO_1 47 // 16
#define POGO_2 48 // 17
#define POGO_3 45 // 23

// Limit SWs
#define LIMIT_1 12
// #define LIMIT_2 13 // SDCARD pin nOw

#define ntc_magnetron 19 // 7
// Mag Pin
#define MAG_PIN 41 // 2

// Voice MOdule UART Pin
#define VOICE_UART_TX 11 // 4
#define VOICE_UART_RX 10 // 15 //2

// #define PUMP1_ADC 6
// #define PUMP2_ADC       7
#ifdef HW_VERSION_9_9_3M
#define ntc_transformer 7
#define MAG_ADC_TEMP 3
#endif
#ifdef HW_VERSION_9_9_3
#define MAG_ADC_TEMP 7
#define ntc_transformer 13
#endif
#define COIL_FAN   46 // previous zcd pin
#define MAG_ADC 4

#define PUMP1_PIN 40
#define PUMP2_PIN 39

#define STIRRER_FAULT 42
#define PUMP_FAULT 20

#define Stirrer_curr 9
#define Pump_curr 6
#define IND_SCL_PIN 35
#define IND_SDA_PIN 36

// #define SOFT_MUTE 9
