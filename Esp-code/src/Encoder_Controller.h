/**
  ******************************************************************************
  * @file                   : Encoder_Controller.h
  * @brief                  : Header for Encoder_Controller.cpp
  * @author                 : Zeel
  ******************************************************************************
  *
  * COPYRIGHT(c) 2024 On2Cook India Pvt. Ltd.
  *
  ******************************************************************************
  */
#ifndef __ENCODER_CONTROLLER_H
#define __ENCODER_CONTROLLER_H

/* Includes --------------------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Includes */
#include <Arduino.h>
#include "pins.h"
#include <SoftwareSerial.h>
#include "New_Encoder.h"
/* END Includes */

/* Defines --------------------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Defines */
#define IND_RX 16
#define IND_TX 15
#define MAG_RX 37
#define MAG_TX 38
/* END Defines */

/* Export Variables --------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Extern */
extern volatile int encoderValueInd;
extern volatile int encoderValueMag;
/* END Extern */

/* Enum for Encoder Types ---------------------------------------------------------------------------------------------------------------------------------------*/
enum {
  ENC_IND,
  ENC_MAG
};

/* Function Prototypes --------------------------------------------------------------------------------------------------------------------------------------------*/
/* BEGIN Function Prototypes */

/**
 * @brief Init Hardware and Interrupt for Encoder
 * @param None
 * @retval None
 */
void Init_Encoders();

/**
 * @brief Update Current Encoder Value for Induction Encoder
 * @retval None
 */
void IRAM_ATTR updateEncoderInd();

/**
 * @brief Update Current Encoder Value for Magnetron Encoder
 * @retval None
 */
void IRAM_ATTR updateEncoderMag();

/**
 * @brief Read Current Encoder Value
 * @param No - ENC_IND/ENC_MAG indicating Encoder of Induction Or Magnetron to be Read
 * @retval int - Current Encoder Count Value
 */
inline int Read_EncoderVal(int No) {
    switch(No) {
        case ENC_IND: return encoderValueInd;
        case ENC_MAG: return encoderValueMag;
        default: return 0;
    }
}
/* END Function Prototypes */

#endif /* __ENCODER_CONTROLLER_H */
