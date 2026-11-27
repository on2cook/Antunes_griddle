#include <Arduino.h>
#include "UART_Controller.h"

// -------------------------------------------------------------------------
// These are the EXACT same flags / variables that BLE_Controller.cpp reads
// and writes. They are NOT redeclared/duplicated - they are the same global
// storage, just extern'd again here so this file can set them too.
//
// This means: whichever path a command comes in on (BLE app or this UART
// link from the STM32 display), the rest of the firmware (loop(),
// Ind_Controller, Mag/Fry logic, Pump/Stirrer control) behaves identically
// and needs no new checks.
// -------------------------------------------------------------------------
extern bool flag_BleQuickStart_Stop_Mag;
extern bool flag_BleQuickStart_Stop_Ind;
extern bool flag_BleQuickStart_Start_Mag;
extern bool flag_BleQuickStart_Start_Ind;
extern bool flag_BleStatus;

extern volatile uint16_t QuickStartSecs_Ind, QuickStartSecs_Mag;

extern uint8_t Ind_Power;
extern uint8_t Mag_Power;

extern float pump_health_factor;
extern uint16_t mlToDeciSecs(float target_ml, float health_factor);
extern void PumpStartDeciSecs(uint16_t deci_secs, uint8_t pump_mode);
extern void PumpStop();

extern void IndController_SetPower(uint8_t);

#define PUMP_MODE_NORMAL   0
#define PUMP_MODE_PURGE    1

// -------------------------------------------------------------------------
// UART-specific state. This buffer/queue pair does not exist anywhere else,
// so it is new by necessity (there is no UART link today) - everything it
// *acts on*, once a full line is parsed, reuses the flags above.
//
// NOTE: do NOT name any buffer "uartRead" - the ESP32 Arduino core already
// defines a low-level function called uartRead() in esp32-hal-uart.h, and a
// same-named global variable silently shadows/collides with it, producing
// exactly the "redeclared as different kind of symbol" errors you hit.
//
// NOTE ON THE QUEUE: onUartReceive() is fired by the ESP32 core's internal
// UART event task whenever a UART_DATA event occurs - it is NOT guaranteed
// to fire once per line. If the STM32 sends two lines back-to-back (e.g.
// IND_ON\r\n immediately followed by MW_ON\r\n), both can already be sitting
// in the driver's ring buffer by the time this callback runs once. A single
// buffer/flag design can only hold one pending line, so the second command
// gets silently dropped or corrupted. The small ring buffer below lets
// onUartReceive() drain and enqueue every complete line it finds in one
// pass, and UARTController_Task() drains the whole queue every loop().
// -------------------------------------------------------------------------
HardwareSerial *stm32Serial = nullptr;

#define UART_CMD_QUEUE_LEN   8
#define UART_CMD_MAX_LEN     64

static char cmdQueue[UART_CMD_QUEUE_LEN][UART_CMD_MAX_LEN];
static volatile uint8_t qHead = 0;   // written by onUartReceive (producer)
static volatile uint8_t qTail = 0;   // written by UARTController_Task (consumer)
static portMUX_TYPE uartQueueMux = portMUX_INITIALIZER_UNLOCKED;

static char stm32RxBuf[UART_CMD_MAX_LEN] = "";
static uint8_t stm32RxLen = 0;

// Cached ml value from the last PUMP_ML= command, used when PUMP_ON
// arrives on its own (STM32 sends these as two separate commands -
// see command table below).
static uint16_t lastPumpMl = 10;

static void ProcessUARTCommand(char *uartCmd);

// -------------------------------------------------------------------------
// Called by the UART driver whenever bytes are sitting in the RX FIFO.
// Drains EVERY complete line present (not just the first) and pushes each
// one onto cmdQueue, so a burst of several commands arriving before this
// callback next runs doesn't lose anything after the first line.
// -------------------------------------------------------------------------
static void onUartReceive()
{
    while (stm32Serial->available())
    {
        char c = (char)stm32Serial->read();

        if (c == '\r')
            continue;

        if (c == '\n')
        {
            stm32RxBuf[stm32RxLen] = '\0';

            portENTER_CRITICAL(&uartQueueMux);
            uint8_t nextHead = (qHead + 1) % UART_CMD_QUEUE_LEN;
            if (nextHead != qTail)
            {
                // Room in the queue - copy the line in.
                strncpy(cmdQueue[qHead], stm32RxBuf, UART_CMD_MAX_LEN - 1);
                cmdQueue[qHead][UART_CMD_MAX_LEN - 1] = '\0';
                qHead = nextHead;
            }
            // else: queue full - drop this line rather than overwrite an
            // unconsumed slot. Should not happen in normal operation with
            // an 8-deep queue and UARTController_Task() called every loop().
            portEXIT_CRITICAL(&uartQueueMux);

            stm32RxLen = 0;
            continue;   // keep draining in case more lines are buffered
        }

        if (stm32RxLen < sizeof(stm32RxBuf) - 1)
        {
            stm32RxBuf[stm32RxLen++] = c;
        }
        else
        {
            // Line too long / garbage - reset rather than overflow.
            stm32RxLen = 0;
        }
    }
}

// -------------------------------------------------------------------------
// UART initialisation
// -------------------------------------------------------------------------

void Init_UART()
{
    stm32Serial = new HardwareSerial(STM32_UART_PORT);
    stm32Serial->begin(STM32_UART_BAUD, SERIAL_8N1, STM32_UART_RX_PIN, STM32_UART_TX_PIN);
    stm32Serial->onReceive(onUartReceive);

    Serial.println("UART link to STM32 initialised");
}

void UART_SendData(const char *data)
{
    if (stm32Serial != nullptr)
    {
        stm32Serial->print(data);
        stm32Serial->print("\r\n");
    }
}

void UART_logupdate(const char *data)
{
    UART_SendData(data);
}

void Uart_file(const char *data)
{
    UART_SendData(data);
}

// -------------------------------------------------------------------------
// Command parser.
//
// This speaks the EXACT command set sent by
// Manual_Mode_screenView.cpp (STM32 side) - not the BLE app's grammar.
// Command -> flag mapping:
//
//   IND_ON            -> flag_BleQuickStart_Start_Ind = 1
//   IND_OFF           -> flag_BleQuickStart_Stop_Ind = 1, QuickStartSecs_Ind = 0
//   IND_PWR=<1-10>    -> Ind_Power = level * 10   (see note below)
//   IND_TIME=<secs>   -> QuickStartSecs_Ind = secs
//
//   MW_ON             -> flag_BleQuickStart_Start_Mag = 1
//   MW_OFF            -> flag_BleQuickStart_Stop_Mag = 1, QuickStartSecs_Mag = 0
//   MW_TIME=<secs>    -> QuickStartSecs_Mag = secs
//
//   PUMP_ML=<5-50>    -> cached in lastPumpMl (no action yet)
//   PUMP_ON           -> PumpStartDeciSecs() using lastPumpMl
//   PUMP_OFF          -> PumpStop()
//
//   MANUAL_MODE_ON    -> starts induction + microwave + pump together
//   MANUAL_MODE_OFF   -> stops all three
//   RESET             -> stops everything, zeroes cached values
//
// NOTE ON IND_PWR SCALING: the STM32 screen uses a 1-10 "level" while the
// BLE-side Ind_Power is 0-100 in steps of 10. I've assumed level * 10 is
// the right mapping (10 % .. 100 %) - confirm this matches how
// IndController_SetPower() expects to receive power, and adjust the *10
// below if not.
//
// uartCmd here is always a local copy handed in by UARTController_Task(),
// so it's safe to read without touching the producer-side stm32RxBuf.
// -------------------------------------------------------------------------
static void ProcessUARTCommand(char *uartCmd)
{
    Serial.printf("UART CMD - %s\r\n", uartCmd);

    if (strstr(uartCmd, "IND_PWR="))
    {
        uint8_t level = atoi(strstr(uartCmd, "=") + 1);
        Ind_Power = level * 10;
        IndController_SetPower(Ind_Power);

        char data[32] = "";
        sprintf(data, "IND_PWR=%d", level);
        UART_SendData(data);
    }
    else if (strstr(uartCmd, "IND_TIME="))
    {
        QuickStartSecs_Ind = atoi(strstr(uartCmd, "=") + 1);
    }
    else if (strstr(uartCmd, "IND_ON"))
    {
        flag_BleQuickStart_Start_Ind = 1;
    }
    else if (strstr(uartCmd, "IND_OFF"))
    {
        flag_BleQuickStart_Stop_Ind = 1;
        QuickStartSecs_Ind = 0;
    }
    else if (strstr(uartCmd, "MW_TIME="))
    {
        QuickStartSecs_Mag = atoi(strstr(uartCmd, "=") + 1);
    }
    else if (strstr(uartCmd, "MW_ON"))
    {
        flag_BleQuickStart_Start_Mag = 1;
    }
    else if (strstr(uartCmd, "MW_OFF"))
    {
        flag_BleQuickStart_Stop_Mag = 1;
        QuickStartSecs_Mag = 0;
    }
    else if (strstr(uartCmd, "PUMP_ML="))
    {
        lastPumpMl = atoi(strstr(uartCmd, "=") + 1);
    }
    else if (strstr(uartCmd, "PUMP_ON"))
    {
        uint16_t deci = mlToDeciSecs((float)lastPumpMl, pump_health_factor);
        PumpStartDeciSecs(deci, PUMP_MODE_NORMAL);
    }
    else if (strstr(uartCmd, "PUMP_OFF"))
    {
        PumpStop();
    }
    else if (strstr(uartCmd, "MANUAL_MODE_ON"))
    {
        flag_BleQuickStart_Start_Ind = 1;
        flag_BleQuickStart_Start_Mag = 1;

        uint16_t deci = mlToDeciSecs((float)lastPumpMl, pump_health_factor);
        PumpStartDeciSecs(deci, PUMP_MODE_NORMAL);
    }
    else if (strstr(uartCmd, "MANUAL_MODE_OFF"))
    {
        flag_BleQuickStart_Stop_Ind = 1;
        QuickStartSecs_Ind = 0;

        flag_BleQuickStart_Stop_Mag = 1;
        QuickStartSecs_Mag = 0;

        PumpStop();
    }
    else if (strstr(uartCmd, "RESET"))
    {
        flag_BleQuickStart_Stop_Ind = 1;
        flag_BleQuickStart_Stop_Mag = 1;
        QuickStartSecs_Ind = 0;
        QuickStartSecs_Mag = 0;
        Ind_Power = 0;
        Mag_Power = 0;
        lastPumpMl = 10;
        PumpStop();
    }
    else if (strstr(uartCmd, "STATUS=?"))
    {
        flag_BleStatus = 1;
    }
}

// -------------------------------------------------------------------------
// Call this once per loop() iteration, same as BLEController_Task().
//
// Drains the ENTIRE queue each call (not just one entry), so a burst of
// commands that arrived together (IND_ON + MW_ON, or MANUAL_MODE_ON plus
// its follow-up IND_PWR=/IND_TIME=/MW_TIME=/PUMP_ML= lines) are all
// processed in order within the same loop() pass instead of trickling out
// one per pass or getting lost.
// -------------------------------------------------------------------------
void UARTController_Task()
{
    char localCmd[UART_CMD_MAX_LEN];
    bool haveCmd;

    do
    {
        haveCmd = false;

        portENTER_CRITICAL(&uartQueueMux);
        if (qTail != qHead)
        {
            strncpy(localCmd, cmdQueue[qTail], UART_CMD_MAX_LEN);
            localCmd[UART_CMD_MAX_LEN - 1] = '\0';
            qTail = (qTail + 1) % UART_CMD_QUEUE_LEN;
            haveCmd = true;
        }
        portEXIT_CRITICAL(&uartQueueMux);

        if (haveCmd)
        {
            ProcessUARTCommand(localCmd);
        }
    } while (haveCmd);
}