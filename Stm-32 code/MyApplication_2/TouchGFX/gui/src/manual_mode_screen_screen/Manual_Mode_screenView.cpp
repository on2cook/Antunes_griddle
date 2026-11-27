#include <gui/manual_mode_screen_screen/Manual_Mode_screenView.hpp>
#include <touchgfx/Unicode.hpp>

#include "usart.h"      // huart1 handle
#include <cstring>
#include <cstdio>

/************************************************
 * Local state used only for UART edge-detection
 * (declared file-static so the .hpp does not need
 * to change beyond the two helper method decls)
 ************************************************/
namespace
{
    bool prevInductionRunning = false;
    bool prevMicrowaveRunning = false;
    bool prevSprayRunning     = false;
}

Manual_Mode_screenView::Manual_Mode_screenView()
{
}

void Manual_Mode_screenView::setupScreen()
{
    Manual_Mode_screenViewBase::setupScreen();

    /************************************************
     * Default Values
     ************************************************/
    inductionLevel = 10;

    // Default timer = 02:00
    inductionTimer = 120;
    MicrowaveTimer = 120;

    // Default Pump = 10 ml
    pumpValue = 10;

    /************************************************
     * Runtime Flags
     ************************************************/
    inductionRunning = false;
    microwaveRunning = false;

    inductionTickCounter = 0;
    microwaveTickCounter = 0;

    /************************************************
     * Update Display
     ************************************************/
    updateInductionLevel();
    updateInductionTimer();
    updateMicrowaveTimer();
    updatePumpValue();

    /************************************************
     * Toggle Buttons OFF by default
     ************************************************/
    Induction_on_off_button.forceState(false);
    Microwave_on_off_button.forceState(false);

    Induction_on_off_button.invalidate();
    Microwave_on_off_button.invalidate();

    sprayRunning = false;
    manualModeRunning = false;

    sprayTimer = 0;

    sprayTickCounter = 0;

    prevInductionRunning = false;
    prevMicrowaveRunning = false;
    prevSprayRunning     = false;
}

void Manual_Mode_screenView::tearDownScreen()
{
    Manual_Mode_screenViewBase::tearDownScreen();
}

/************************************************
 *
 * Called every GUI Tick
 *
 * 60 Ticks = 1 Second
 *
 ************************************************/
void Manual_Mode_screenView::handleTickEvent()
{
    Manual_Mode_screenViewBase::handleTickEvent();

    /************************************************
     * Read Toggle Button State
     ************************************************/
    inductionRunning = Induction_on_off_button.getState();
    microwaveRunning = Microwave_on_off_button.getState();

    /************************************************
     * INDUCTION COUNTDOWN
     ************************************************/
    if (inductionRunning)
    {
        inductionTickCounter++;

        if (inductionTickCounter >= 60)
        {
            inductionTickCounter = 0;

            if (inductionTimer > 0)
            {
                inductionTimer--;

                updateInductionTimer();
            }

            if (inductionTimer == 0)
            {
                inductionRunning = false;

                Induction_on_off_button.forceState(false);
                Induction_on_off_button.invalidate();
            }
        }
    }
    else
    {
        inductionTickCounter = 0;
    }

    /************************************************
     * MICROWAVE COUNTDOWN
     ************************************************/
    if (microwaveRunning)
    {
        microwaveTickCounter++;

        if (microwaveTickCounter >= 60)
        {
            microwaveTickCounter = 0;

            if (MicrowaveTimer > 0)
            {
                MicrowaveTimer--;

                updateMicrowaveTimer();
            }

            if (MicrowaveTimer == 0)
            {
                microwaveRunning = false;

                Microwave_on_off_button.forceState(false);
                Microwave_on_off_button.invalidate();
            }
        }
    }
    else
    {
        microwaveTickCounter = 0;
    }
    /************************************************
     * SPRAY TIMER
     ************************************************/
    if (sprayRunning)
    {
        sprayTickCounter++;

        if (sprayTickCounter >= 60)
        {
            sprayTickCounter = 0;

            if (sprayTimer > 0)
            {
                sprayTimer--;
            }

            if (sprayTimer == 0)
            {
                sprayRunning = false;

                Spray_button.setPressed(false);

                Spray_button.invalidate();
            }
        }
    }

    /************************************************
     * AUTO STOP MANUAL MODE
     ************************************************/
    if (!inductionRunning &&
        !microwaveRunning &&
        !sprayRunning)
    {
        if (Manualmode_on_off_button.getState())
        {
            Manualmode_on_off_button.forceState(false);
            Manualmode_on_off_button.invalidate();
        }
    }

    /************************************************
     * UART1 EDGE DETECTION
     *
     * Fires exactly once per state transition, no
     * matter whether the change came from the user
     * pressing a toggle directly, from the manual
     * mode button, or from a timer running out.
     ************************************************/
    if (inductionRunning && !prevInductionRunning)
    {
        sendUartCommand("IND_ON");
    }
    else if (!inductionRunning && prevInductionRunning)
    {
        sendUartCommand("IND_OFF");
    }
    prevInductionRunning = inductionRunning;

    if (microwaveRunning && !prevMicrowaveRunning)
    {
        sendUartCommand("MW_ON");
    }
    else if (!microwaveRunning && prevMicrowaveRunning)
    {
        sendUartCommand("MW_OFF");
    }
    prevMicrowaveRunning = microwaveRunning;

    if (sprayRunning && !prevSprayRunning)
    {
        sendUartCommand("PUMP_ON");
    }
    else if (!sprayRunning && prevSprayRunning)
    {
        sendUartCommand("PUMP_OFF");
    }
    prevSprayRunning = sprayRunning;
}

/************************************************
 *
 * Display Update Functions
 *
 ************************************************/

void Manual_Mode_screenView::updateInductionLevel()
{
    Unicode::snprintf(
        Induction_powerBuffer,
        INDUCTION_POWER_SIZE,
        "%d",
        inductionLevel);

    Induction_power.invalidate();
}

void Manual_Mode_screenView::updateInductionTimer()
{
    uint8_t minutes = inductionTimer / 60;
    uint8_t seconds = inductionTimer % 60;

    Unicode::snprintf(
        Induction_timerBuffer,
        INDUCTION_TIMER_SIZE,
        "%02d:%02d",
        minutes,
        seconds);

    Induction_timer.invalidate();
}

void Manual_Mode_screenView::updateMicrowaveTimer()
{
    uint8_t minutes = MicrowaveTimer / 60;
    uint8_t seconds = MicrowaveTimer % 60;

    Unicode::snprintf(
        Microwave_timerBuffer,
        MICROWAVE_TIMER_SIZE,
        "%02d:%02d",
        minutes,
        seconds);

    Microwave_timer.invalidate();
}

void Manual_Mode_screenView::updatePumpValue()
{
	Unicode::snprintf(
	    SpraymlBuffer,
	    SPRAYML_SIZE,
	    "%dml",
	    pumpValue);

    Sprayml.invalidate();
}

/************************************************
 *
 * Induction Power
 *
 ************************************************/

void Manual_Mode_screenView::increaseLevel()
{
    if (inductionLevel < 10)
    {
        inductionLevel++;
        updateInductionLevel();

        sendUartValue("IND_PWR", inductionLevel);
    }
}

void Manual_Mode_screenView::decreaseLevel()
{
    if (inductionLevel > 1)
    {
        inductionLevel--;
        updateInductionLevel();

        sendUartValue("IND_PWR", inductionLevel);
    }
}

/************************************************
 *
 * Induction Timer
 *
 ************************************************/

void Manual_Mode_screenView::inductiontimer_increase()
{
    if (inductionTimer <= 3590)      // Max 59:55
    {
        inductionTimer += 5;
        updateInductionTimer();

        sendUartValue("IND_TIME", inductionTimer);
    }
}

void Manual_Mode_screenView::inductiontimer_decrease()
{
    if (inductionTimer >= 5)
    {
        inductionTimer -= 5;
        updateInductionTimer();

        sendUartValue("IND_TIME", inductionTimer);

        if (inductionTimer == 0)
        {
            inductionRunning = false;

            Induction_on_off_button.forceState(false);
            Induction_on_off_button.invalidate();
        }
    }
}

/************************************************
 *
 * Microwave Timer
 *
 ************************************************/

void Manual_Mode_screenView::Microwavetimer_increase()
{
    if (MicrowaveTimer <= 3590)
    {
        MicrowaveTimer += 5;
        updateMicrowaveTimer();

        sendUartValue("MW_TIME", MicrowaveTimer);
    }
}

void Manual_Mode_screenView::Microwavetimer_decrease()
{
    if (MicrowaveTimer >= 5)
    {
        MicrowaveTimer -= 5;
        updateMicrowaveTimer();

        sendUartValue("MW_TIME", MicrowaveTimer);

        if (MicrowaveTimer == 0)
        {
            microwaveRunning = false;

            Microwave_on_off_button.forceState(false);
            Microwave_on_off_button.invalidate();
        }
    }
}

/************************************************
 *
 * Pump Control
 *
 ************************************************/

void Manual_Mode_screenView::increasepump()
{
    if (pumpValue < 50)
    {
        pumpValue += 2;

        if (pumpValue > 50)
        {
            pumpValue = 50;
        }

        updatePumpValue();

        sendUartValue("PUMP_ML", pumpValue);
    }
}

void Manual_Mode_screenView::decreasepump()
{
    if (pumpValue > 5)
    {
        pumpValue -= 2;

        if (pumpValue < 5)
        {
            pumpValue = 5;
        }

        updatePumpValue();

        sendUartValue("PUMP_ML", pumpValue);
    }
}

void Manual_Mode_screenView::spraybutton()
{
    if (!sprayRunning)
    {
        sprayRunning = true;

        Spray_button.setPressed(true);

        Spray_button.invalidate();

        sprayTickCounter = 0;

		sprayTimer = pumpValue / 10;

        // NOTE: PUMP_ON / PUMP_OFF are sent from the
        // edge-detection block in handleTickEvent, so
        // no explicit send is needed here.
    }
}

void Manual_Mode_screenView::manualmodebutton()
{
    manualModeRunning = Manualmode_on_off_button.getState();

    if (manualModeRunning)
    {
        /*********************************************
         * Start Induction
         *********************************************/
        inductionRunning = true;

        Induction_on_off_button.forceState(true);
        Induction_on_off_button.invalidate();

        /*********************************************
         * Start Microwave
         *********************************************/
        microwaveRunning = true;

        Microwave_on_off_button.forceState(true);
        Microwave_on_off_button.invalidate();

        Spray_button.setPressed(true);
        Spray_button.invalidate();

        /*********************************************
         * Start Spray
         *********************************************/
        spraybutton();

        sendUartCommand("MANUAL_MODE_ON");

        // Announce the starting values so the receiving
        // device knows exactly what "ON" means, not just
        // that it turned on.
        sendUartValue("IND_PWR", inductionLevel);
        sendUartValue("IND_TIME", inductionTimer);
        sendUartValue("MW_TIME", MicrowaveTimer);
        sendUartValue("PUMP_ML", pumpValue);
    }
    else
    {
        /*********************************************
         * Stop Everything
         *********************************************/
        inductionRunning = false;
        microwaveRunning = false;

        sprayRunning = false;
        sprayTimer = 0;
        sprayTickCounter = 0;

        inductionTickCounter = 0;
        microwaveTickCounter = 0;

        Induction_on_off_button.forceState(false);
        Microwave_on_off_button.forceState(false);

        Induction_on_off_button.invalidate();
        Microwave_on_off_button.invalidate();

        Spray_button.setPressed(false);
        Spray_button.invalidate();

        sendUartCommand("MANUAL_MODE_OFF");
    }
}

void Manual_Mode_screenView::resetvalues()
{
    /*****************************************
     * Reset Values
     *****************************************/
    inductionLevel = 10;

    inductionTimer = 120;

    MicrowaveTimer = 120;

    pumpValue = 10;

    /*****************************************
     * Stop Running
     *****************************************/
    inductionRunning = false;
    microwaveRunning = false;
    sprayRunning = false;
    manualModeRunning = false;

    inductionTickCounter = 0;
    microwaveTickCounter = 0;
    sprayTickCounter = 0;

    sprayTimer = 0;

    /*****************************************
     * Reset Toggle Buttons
     *****************************************/
    Induction_on_off_button.forceState(false);
    Microwave_on_off_button.forceState(false);
    Manualmode_on_off_button.forceState(false);

    Induction_on_off_button.invalidate();
    Microwave_on_off_button.invalidate();
    Manualmode_on_off_button.invalidate();

    /*****************************************
     * Update Display
     *****************************************/
    updateInductionLevel();
    updateInductionTimer();
    updateMicrowaveTimer();
    updatePumpValue();

    Spray_button.setPressed(false);
    Spray_button.invalidate();

    sendUartCommand("RESET");
}

/************************************************
 *
 * UART1 Command Helpers
 *
 * Every command is a plain ASCII line terminated
 * with "\r\n" so it can be read on any serial
 * terminal. See UART_Command_List.md for the full
 * protocol reference table.
 *
 ************************************************/

void Manual_Mode_screenView::sendUartCommand(const char* cmd)
{
    char line[48];
    std::snprintf(line, sizeof(line), "%s\r\n", cmd);

    HAL_UART_Transmit(&huart1,
                       reinterpret_cast<uint8_t*>(line),
                       static_cast<uint16_t>(std::strlen(line)),
                       100);
}

void Manual_Mode_screenView::sendUartValue(const char* cmd, int value)
{
    char line[48];
    std::snprintf(line, sizeof(line), "%s=%d\r\n", cmd, value);

    HAL_UART_Transmit(&huart1,
                       reinterpret_cast<uint8_t*>(line),
                       static_cast<uint16_t>(std::strlen(line)),
                       100);
}
