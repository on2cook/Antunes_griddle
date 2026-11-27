/**
* @brief Init Bluetooth Stack
* @param None
* @retval None */
#pragma once
#include <BLEDevice.h>
#include <BLECharacteristic.h>
void Init_BLE();
typedef enum
{
  MODE_IDLE = 0,
  MODE_GRILL = 1,
  MODE_BAKE = 2,
  MODE_STEAM = 3,
  MODE_ROAST = 4,
  MODE_RECIPE = 5,
  MODE_MANUAL = 6,
  MODE_REHEAT = 7
} CookingMode;

// Helper function to convert mode enum to string
inline const char *GetCookingModeName(CookingMode mode)
{
  switch (mode)
  {
  case MODE_IDLE:
    return "IDLE";
  case MODE_GRILL:
    return "GRILL";
  case MODE_BAKE:
    return "BAKE";
  case MODE_REHEAT:
    return "REHEAT";
  case MODE_STEAM:
    return "STEAM";
  case MODE_ROAST:
    return "ROAST";
  case MODE_RECIPE:
    return "RECIPE";
  case MODE_MANUAL:
    return "MANUAL";

  default:
    return "UNKNOWN";
  }
}
typedef struct On2cook_parameters
{
  uint64_t UTC_Time = 0;
  char MAC_id[30] = "";
  uint32_t ON_count = 0;
  uint16_t IGBT_Temp = 0;
  uint16_t Glass_Temp = 0;
  float Ambient_temp = 0;
  float Magnetron_Curernt = 0;
  float Induction_current = 0;
  float Induction_voltage = 0;
  float Coil_Temp = 0;
  float Pan_Temp = 0;
  float Pcb_Temp = 0;
  bool mode = 0;
  bool mag_on = 0;
  bool ind_on = 0;
  char recipename[40] = "";
  uint8_t total_step = 0;
  uint8_t step_no = 0;
  uint16_t time_left = 0;
  uint8_t IndPower = 0;
  uint8_t MagPower = 0;
  uint8_t Ind_recipe_time = 0;
  uint8_t Mag_recipe_time = 0;
  float Xmer_ntc = 0;
  float Mag_ntc = 0;
  CookingMode cooking_mode = MODE_IDLE;
} on2cook_parameters;

extern BLECharacteristic *characteristic;   // <-- GLOBAL ACCESS
extern BLECharacteristic *characteristic_file;

/**
* @brief Send Data to Ble Device using Notify
* @param None
* @retval None */
void BLE_SendData(char *data);

/**
 * @brief send log data to ble using notify
 */
 void BLE_logupadte(char *);
    void Ble_file(char *);
/**
 * @brief live log 
*/
/**
* @brief Tick function Data Recieved On Ble
* @param None
* @retval None */
void BLEController_Task();
void startWifiOTA();