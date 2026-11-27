#include "pins.h"
/**
 * @brief I2C Isr function called
 * @param int No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron is to be Read
 * @retval int - Current Encoder Count Value */
void receiveEvent(int howMany);

/**
 * @brief Read Current Encoder Value
 * @param int No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron is to be Read
 * @retval int - Current Encoder Count Value */
void requestEvent();

/**
 * @brief Read Current Encoder Value
 * @param int No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron is to be Read
 * @retval int - Current Encoder Count Value */
void Init_IndController();

/**
 * @brief Read Current Encoder Value
 * @param int No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron is to be Read
 * @retval int - Current Encoder Count Value */
void IndController_SetPower(uint8_t Perc);

/**
 * @brief Read Current Encoder Value
 * @param int No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron is to be Read
 * @retval int - Current Encoder Count Value */
void IndController_PowerOn(bool On);

/**
 * @brief Read Current Encoder Value
 * @param int No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron is to be Read
 * @retval int - Current Encoder Count Value */
uint8_t IndController_ReadError();

/**
 * @brief Read Current Encoder Value
 * @param int No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron is to be Read
 * @retval int - Current Encoder Count Value */
bool IndController_CheckNoPan();

uint8_t Indcontroller_IGBTTemp();
uint8_t Indcontroller_GlassTemp();
uint8_t Indcontroller_IndCurr();
uint8_t Indcontroller_IndVolt();
