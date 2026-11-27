#include <Arduino.h>
#include <Wire.h>
#include "Ind_Controller.h"
#include "Disp_Controller.h"
#include "BLE_Controller.h"

#define nodeAddress 0x39
extern volatile bool flag_QuickStartCompleted_Ind , flag_QuickStartRunning_Ind , flag_RecipeInstructionRunning_Ind,flag_RecipeInstructionCompleted_Ind;
extern volatile bool flag_QuickStartRunning_Mag, flag_RecipeInstructionRunning_Mag; 
extern bool live_log ;
typedef enum
{

  ERROR_NO = (uint8_t)0,
  ERROR_RESERVED = (uint8_t)1,
  ERROR_CIRCUIT = (uint8_t)2,
  ERROR_IGBT_OVER_TMP = (uint8_t)3,
  ERROR_IGBT_NTC = (uint8_t)4,
  ERROR_PAN_OVER_TMP = (uint8_t)5,
  ERROR_PAN_NTC = (uint8_t)6,
  ERROR_OCP = (uint8_t)7,
  ERROR_OVP = (uint8_t)8,
  ERROR_UVP = (uint8_t)9,
  ERROR_I2C = (uint8_t)10

} ErrorCode_TypeDef;

typedef enum
{
  NO_PAN = 1,
  HAVE_PAN = 0

} CheckPan_TypeDef;

enum
{
  BUZZ_OFF = 0,
  BUZZ_BEEP200MS,
  BUZZ_2BEEP,
  BUZZ_1SECBEEP,
};

typedef union
{
  struct
  {
    uint8_t error : 4;
    uint8_t NoPan : 1;
    uint8_t inverse : 3;
    // uint8_t NoPan : 1;
  } flagBit;
  uint8_t m_data;
} IH_Status_FLAG;

typedef union
{
  struct
  {
    uint8_t fan : 1;
    uint8_t beep : 2;
    uint8_t on_off : 1;
    uint8_t inverse : 4;
  } flagBit;
  uint8_t m_data;
} ControlSet_Flag;

struct Ind_Read_
{
  uint8_t AD_TempIGBT;
  uint8_t AD_TempPad;
  uint8_t AD_IndCur;
  uint8_t AD_IndAc;
  IH_Status_FLAG IH_Status_App;
  uint8_t CheckSum;
};

struct Ind_Read_ Ind_Read;

struct Ind_Write_
{
  uint8_t PowerStep;
  uint8_t ModeSet;
  ControlSet_Flag ControlSet_App;
  uint8_t CheckSum;
};

struct Ind_Write_ Ind_Write;

const unsigned char power[] = {6, 15, 30, 50, 60, 70, 80, 95, 105};                   // Corresponding power*20
                                                                                      //{120W,300W,600W,900W,1200W,1400W,1600W,1800W,2000W}
const unsigned char temperature[] = {60, 80, 100, 120, 140, 160, 180, 200, 220, 240}; // temperature

bool flag_PowerAdj = 0;
uint32_t PowerAdj_Tick = 0;

bool flag_IndOff = 0;
uint8_t Ind_OffCounter = 0;
bool INDUCTION_STATE = 0;
bool power_zero_flag = false;
// Init Audio Related
void Init_IndController()
{
  // Init I2C Slave
  // Wire1.begin((uint8_t)nodeAddress, IND_SDA_PIN, IND_SCL_PIN,100000);
  bool res = Wire1.begin((uint8_t)nodeAddress, IND_SDA_PIN, IND_SCL_PIN, 100000);
  if (!res)
  {
    Serial.println("I2C slave init failed");
    ESP.restart();
    // while(1) delay(100);
  }
  Wire1.onReceive(receiveEvent); // register event
  Wire1.onRequest(requestEvent);

  Ind_Write.ControlSet_App.flagBit.fan = 1;
}

/*
  Power Perc   Step
  0             off
  20             0
  40             1
  60             2
  80             3
  100            4
*/
void IndController_SetPower(uint8_t Perc)
{

  /*
  if (Perc > 80)
  {
    Ind_Write.PowerStep = 4;
  }
  else if (Perc > 60)
  {
    Ind_Write.PowerStep = 3;
  }
  else if (Perc > 40)
  {
    Ind_Write.PowerStep = 2;
  }
  else if (Perc > 20)
  {
    Ind_Write.PowerStep = 1;
  }
  else if (Perc > 0)
  {
    Ind_Write.PowerStep = 0;
  }
  else
  {
    // Ind_Write.PowerStep = 0;
    Ind_Write.ControlSet_App.flagBit.on_off = 0;
  }
  */

  // if (Perc != 0)
  // {
  //   if (Perc == 100)
  //     Perc = 80;
  //   else if(Perc == 90)
  //     Perc = 70;
  //   else if(Perc == 80)
  //     Perc = 60;
  //   else if(Perc == 70)
  //     Perc = 50;
  //   else if(Perc == 60)
  //     Perc = 40;
  //   else if(Perc == 50)
  //     Perc = 30;
  //   else if(Perc == 40)
  //     Perc = 20;
  //   else
  //     Perc = 10;

  //   Ind_Write.PowerStep = (Perc / 10) - 1;
  // }
  // else
  // {
  //   Ind_Write.PowerStep = 1;
  //   Ind_Write.ControlSet_App.flagBit.on_off = 0;
  // }

  // if (Ind_Write.PowerStep < 4)
  // {
  //   Ind_Write.ModeSet = 2;
  // }
  // else
  // {
  //   Ind_Write.ModeSet = 1;
  // }

  char data[50] = "";
  sprintf(data, "INDPOWER=%d", Perc);
  BLE_SendData(data);
  if (Perc != 0)
  {
    if (Perc > 90)
    {
      Perc = 90;
    }

    Ind_Write.PowerStep = (Perc / 10) - 1;
    if (power_zero_flag)
    {
      flag_PowerAdj = 1;
      PowerAdj_Tick = millis();
      Ind_Write.ControlSet_App.flagBit.on_off = 1;
      power_zero_flag = false;
    }
  }
  else
  {
    Ind_Write.PowerStep = 1;
    Ind_Write.ControlSet_App.flagBit.on_off = 0;
    power_zero_flag = true;
  }

  if (Ind_Write.PowerStep < 4)
  {
    Ind_Write.ModeSet = 2;
  }
  else
  {
    Ind_Write.ModeSet = 1;
  }

}

void IndController_PowerOn(bool On)
{
  if (On == 1)
  {
    flag_PowerAdj = 1;
    PowerAdj_Tick = millis();
    // Display_Invert(DISP_IND, 0);
    Ind_Write.ControlSet_App.flagBit.on_off = 1;
    INDUCTION_STATE = 1;
  }
  else
  {
    INDUCTION_STATE = 0;
    // Display_Invert(DISP_IND, 1);
    // Ind_Write.ControlSet_App.flagBit.on_off = 0;
    flag_IndOff = 1;
  }
}

uint8_t IndController_ReadError()
{
  return Ind_Read.IH_Status_App.flagBit.error;
}

bool IndController_CheckNoPan()
{
  // Serial.printf("data=%d\n",Ind_Read.IH_Status_App.m_data);
  return (Ind_Read.IH_Status_App.flagBit.NoPan);
}

uint8_t Indcontroller_IGBTTemp()
{
  return Ind_Read.AD_TempIGBT;
}
uint8_t Indcontroller_GlassTemp()
{
  return Ind_Read.AD_TempPad;
}
uint8_t Indcontroller_IndCurr()
{
  if (  flag_QuickStartRunning_Ind || flag_RecipeInstructionRunning_Ind )
  {
  return Ind_Read.AD_IndCur;
  }
  else {
    return 0 ;
  }
}
uint8_t Indcontroller_IndVolt()
{
  return Ind_Read.AD_IndAc;
}
// function that executes whenever data is received from master
// this function is registered as an event, see setup()
void receiveEvent(int howMany)
{
  uint8_t I2C_Data[10] = "", index_ = 0;
  //
  //  while (1 < Wire1.available()) { // loop through all but the last
  //    char c = Wire1.read(); // receive byte as a character
  //    Serial.print(c);         // print the character
  // //
  //  }
  //  int x = Wire1.read();    // receive byte as an integer
  //  Serial.println(x);         // print the integer

  while (Wire1.available())
  {
    // loop through all but the last
    I2C_Data[index_] = Wire1.read(); // receive byte as a character
                                     // Serial.printf("%02x ", I2C_Data[index_]); // print the character
    index_++;
  }
  //
  //  Serial.println();
  // uint8_t Checksum = I2C_Data[0] + I2C_Data[1] + I2C_Data[2];
  // if ((index_ > 2) && (Checksum == I2C_Data[3]))
  // {
  //   Ind_Read.AD_TempIGBT = I2C_Data[0];
  //   Ind_Read.AD_TempPad = I2C_Data[1];
  //   Ind_Read.IH_Status_App.m_data = I2C_Data[2];
  // }
  // uint8_t Checksum = I2C_Data[0] + I2C_Data[1] + I2C_Data[2] + I2C_Data[3] ;
  // if ((index_ > 3) && (Checksum == I2C_Data[4]))
  // {
  //   Ind_Read.AD_TempIGBT = I2C_Data[0];
  //   Ind_Read.AD_TempPad = I2C_Data[1];
  //   Ind_Read.AD_IndCur = I2C_Data[2];
  //   Ind_Read.IH_Status_App.m_data = I2C_Data[3];
  // }
  uint8_t Checksum = I2C_Data[0] + I2C_Data[1] + I2C_Data[2] + I2C_Data[3] + I2C_Data[4];
  if ((index_ > 4) && (Checksum == I2C_Data[5]))
  {
    Ind_Read.AD_TempIGBT = I2C_Data[0];
    Ind_Read.AD_TempPad = I2C_Data[1];
    Ind_Read.AD_IndCur = I2C_Data[2];
    Ind_Read.AD_IndAc = I2C_Data[3];
    Ind_Read.IH_Status_App.m_data = I2C_Data[4];
  }
}

void requestEvent()
{
  // Ind_Write.ControlSet_App.flagBit.fan = !Ind_Write.ControlSet_App.flagBit.fan;
  //  Serial.println("Req Rxed");

  uint8_t IIC_temp = 0;
  IIC_temp = (Ind_Write.ControlSet_App.m_data & 0x0F);
  IIC_temp = ((~IIC_temp) & 0X0F);
  Ind_Write.ControlSet_App.flagBit.inverse = IIC_temp & 0x0F;

  uint8_t I2C_WriteBuf[4];
  I2C_WriteBuf[0] = Ind_Write.ControlSet_App.m_data;
  // I2C_WriteBuf[1] = Ind_Write.PowerStep ;

  if (flag_PowerAdj && ((millis() - PowerAdj_Tick) < 2000))
  {
    // flag_PowerAdj = 0;
    I2C_WriteBuf[1] = power[Ind_Write.PowerStep + 1];
  }
  else
  {
    flag_PowerAdj = 0;
    I2C_WriteBuf[1] = power[Ind_Write.PowerStep];
  }

  I2C_WriteBuf[2] = Ind_Write.ModeSet;

  // Wire1.write(Ind_Write.ControlSet_App.m_data,1);
  // Wire1.write(Ind_Write.PowerStep,1);
  // Wire1.write(Ind_Write.ModeSet,1);

  // Ind_Write.CheckSum = Ind_Write.ControlSet_App.m_data + Ind_Write.PowerStep + Ind_Write.ModeSet;
  I2C_WriteBuf[3] = I2C_WriteBuf[0] + I2C_WriteBuf[1] + I2C_WriteBuf[2];
  // Wire1.write(Ind_Write.CheckSum,1);

  // Wire1.write(nodePayload, PAYLOAD_SIZE);
  // Serial.print("Sensor value: ");  // for debugging purposes.
  // Serial.println(nodePayload[1]); // for debugging purposes.

  Wire1.write(I2C_WriteBuf, 4);
  // Serial.printf("Ind_Write.ControlSet_App.m_data = %02x\r\n", Ind_Write.ControlSet_App.m_data);
  // Serial.printf("Ind_Write.PowerStep = %02x\r\n", Ind_Write.PowerStep);
  // Serial.printf("Ind_Write.ModeSet = %02x\r\n", Ind_Write.ModeSet);
  // Serial.printf("Ind_Write.CheckSum = %02x\r\n", I2C_WriteBuf[3]);
  // Serial.println("Req Rxed");

  // Serial.printf("Ind_Write.CheckSum = %02x\r\n", Ind_Write.CheckSum);

  if (flag_IndOff == 1)
  {
    if (Ind_OffCounter > 5)
    {
      flag_IndOff = 0;
      Ind_Write.ControlSet_App.flagBit.on_off = 0;
      Ind_OffCounter = 0;
    }
    else
    {
      Ind_OffCounter++;
    }
  }
}