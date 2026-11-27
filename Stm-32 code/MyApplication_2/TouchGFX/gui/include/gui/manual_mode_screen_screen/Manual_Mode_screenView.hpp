#ifndef MANUAL_MODE_SCREENVIEW_HPP
#define MANUAL_MODE_SCREENVIEW_HPP

#include <gui_generated/manual_mode_screen_screen/Manual_Mode_screenViewBase.hpp>
#include <gui/manual_mode_screen_screen/Manual_Mode_screenPresenter.hpp>

class Manual_Mode_screenView : public Manual_Mode_screenViewBase
{
public:
    Manual_Mode_screenView();
    virtual ~Manual_Mode_screenView() {}

    /************************************************
     * Screen Functions
     ************************************************/
    virtual void setupScreen();
    virtual void tearDownScreen();
    virtual void handleTickEvent();

    /************************************************
     * Induction Power
     ************************************************/
    virtual void increaseLevel();
    virtual void decreaseLevel();

    /************************************************
     * Induction Timer
     ************************************************/
    virtual void inductiontimer_increase();
    virtual void inductiontimer_decrease();

    /************************************************
     * Microwave Timer
     ************************************************/
    virtual void Microwavetimer_increase();
    virtual void Microwavetimer_decrease();

    /************************************************
     * Pump
     ************************************************/
    virtual void increasepump();
    virtual void decreasepump();

    /************************************************
     * Reset
     ************************************************/
    virtual void resetvalues();

    /************************************************
     * Spray Button
     ************************************************/
    virtual void spraybutton();

    /************************************************
     * Manual Mode Button
     ************************************************/
    virtual void manualmodebutton();

private:

    /************************************************
     * User Values
     ************************************************/
    uint8_t inductionLevel;
    uint16_t inductionTimer;
    uint16_t MicrowaveTimer;
    uint8_t pumpValue;

    /************************************************
     * Running Flags
     ************************************************/
    bool inductionRunning;
    bool microwaveRunning;
    bool sprayRunning;
    bool manualModeRunning;

    /************************************************
     * Tick Counters
     ************************************************/
    uint8_t inductionTickCounter;
    uint8_t microwaveTickCounter;
    uint8_t sprayTickCounter;

    /************************************************
     * Spray Timer (seconds)
     ************************************************/
    uint16_t sprayTimer;

    /************************************************
     * Display Update Functions
     ************************************************/
    void updateInductionLevel();
    void updateInductionTimer();
    void updateMicrowaveTimer();
    void updatePumpValue();

    /************************************************
     * UART1 Command Helpers
     *
     * All outgoing commands are plain ASCII text
     * terminated with "\r\n". See UART_Command_List.md
     * for the full protocol reference.
     ************************************************/
    void sendUartCommand(const char* cmd);
    void sendUartValue(const char* cmd, int value);
};

#endif // MANUAL_MODE_SCREENVIEW_HPP
