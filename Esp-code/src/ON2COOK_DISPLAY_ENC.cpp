#include <SimpleMenu.h>
#include "pins.h"
#include "New_Encoder.h"
#include "Disp_Controller.h"
#include "Encoder_Controller.h"
#include "Audio_Controller.h"
#include "UART_Controller.h"
#include "BLE_Controller.h"
#include "Ind_Controller.h"
#include "stdbool.h"
#include <PinButton.h>
#include <StateMachine.h>
#include "FS.h"
#include "SPIFFS.h"
#include <ArduinoJson.h>
#include "ArduinoTrace.h"
#include "RTClib.h"
#include "time.h"
#include <sys/time.h>
#include "nvs_flash.h"
#include "nvs.h"
#include <WiFi.h>
#include "FTP_server.h"
#include <FTPServer.h>
#include "ACS712.h"
#include "Debug.h"
#include <esp_now.h>
#include <WiFi.h>
#include "SD_MMC.h"
#include "SD_Logger.h" 
#include <WebServer.h>
ACS712 ACS(4, 3.3, 4095, 66);
#define maxontime 240
#define maxofftime 60
#define FRY_MAX_HRS 7200
#define PUMP_ML_PER_SEC        8.9656f
#define PUMP_OVERHEAD_ML       3.1365f
#define PUMP_DECI_PER_SEC      10.0f

#define PUMP_RECIPE_ML_PER_SEC     8.8936f
#define PUMP_RECIPE_OVERHEAD_ML    2.2472f

#define PUMP_MODE_NORMAL   0
#define PUMP_MODE_PURGE    1

float pump_health_factor = 1.0f;

 bool flag_PumpOn = 0;


uint16_t PumpRunDeciSecs = 0;
uint32_t PumpRunMs = 0;
uint32_t PumpStartMs = 0;

uint16_t PumpTargetMl = 10;
uint16_t MaxMagOn_time = 0;
uint16_t MaxMagoff_time = 0;
volatile uint16_t ontime_counter = 0;
uint16_t offtime_counter = 0;
char WiFi_ssid[50] = "";
char WiFi_password[60] = "";
bool flag_PurgeOn = 0; // Flag to indicate purge operation is active
extern FTPServer ftpSrv;
bool flag_BleRecipe_delete = 0;
extern bool flag_ftpserveron;
uint32_t dev_oncount = 0;
int started_on = -1;
float Rinf = 0.0;
float mag_temp = 0, coil_temp = 0, pcb_temp = 0, oil_temp = 0;
extern char mac_id[30];
char Pan_type[10] = "";
volatile uint32_t File_Full_Size = 0;
volatile uint32_t Seek_position = 0;
void read_file1();
void ls_file();
bool IsDeviceBusy(void);
char command[150] = "";
char tempString[500] = "";
char temp[5] = "";
volatile uint16_t spot = 0;
bool log_start = 0;
bool ble_recvfile = 0;
static bool pending_mag_quickstart_transition = false;
static uint32_t transition_delay = 0;
static bool pending_ind_quickstart_transition = false;
static uint32_t ind_transition_delay = 0;
extern File recfile;
char log_file[30] = "";
bool list_file = 0;
bool list_recipes;
bool list_logs;
bool test_run;
bool delete_log;
bool readlog_start = 0;
char readlog_file[50] = "";
extern volatile bool ota_requested; // defined in BLE_Controller.cpp
volatile bool ota_mode = false;
int16_t Volume = -1;
#define MAX_RECIPE_INGREDIENTS 100
#define MAX_RECIPE_INSTRUCTIONS 100
#define MAX_RECIPE_FILES 200
#define MAX_RECIPE_FILENAMELENGTH 40
#define MAX_RECIPE_FILESIZEKB 20
RTC_DS1307 rtc;
uint8_t day = 0, month = 0;
uint16_t year = 0;
extern bool OTA_update;
extern on2cook_parameters on2cook_para;
char menu_msg[20] = {0};

recipe_Ingredients_ struct_recipeIngredients[MAX_RECIPE_INGREDIENTS];

uint8_t recipeIngredients_counts = 0;
uint8_t LID_STATUS = 0;

typedef struct Blebackup_state
{
  bool recipe_mode;
  bool Ingredient_mode;
  bool Cooking_mode;
  bool Fry_mode;
  bool quick_run_ind;
  bool quick_run_mag;
} Blebackup_state;

recipe_Instructions_ struct_recipeInstructions[MAX_RECIPE_INSTRUCTIONS];

Blebackup_state Log_execution;

uint8_t recipeInstructions_counts = 0;

char file_readbuffer[MAX_RECIPE_FILESIZEKB * 1024] = "";
char audio_sendfile[600] = "";
uint8_t recipefiles_count = 0;
char recipefiles_name[MAX_RECIPE_FILES][MAX_RECIPE_FILENAMELENGTH];

char recipe_names[MAX_RECIPE_FILES][MAX_RECIPE_FILENAMELENGTH];
char recipe_audioname[500];
char recipe_audio1[MAX_RECIPE_FILES][30];
char recipe_audio2[MAX_RECIPE_FILES][30];
volatile bool flag_Stirrerind = 0;
uint8_t cur_recipe_sel_index = 0;
uint8_t category = 0;
uint8_t cur_ingre_sel_index = 0;
int8_t last_cur_ingre_sel_index = -1;

uint8_t cur_instruction_sel_index = 0;
uint8_t last_cur_instruction_sel_index = 0;

uint8_t cur_audio_index = 0;
static bool toggleBeepVoice = false;
int dummy = 0;
// Updated macro - use 70W as the floor since that's the lowest cap

#define SAFE_IND_POWER(p) (                                                                                             \
    low_voltage_zone == 2 ? min((uint16_t)(p), (uint16_t)70) : low_voltage_zone == 1 ? min((uint16_t)(p), (uint16_t)80) \
                                                                                     : (uint16_t)(p))
/////////-------Thermistor parameters (for NRBG10373510B2F)-------------------////////////
const float R1 = 10000.0;           // 10kΩ resistor in voltage divider
const float R0 = 5000.0;            // Thermistor resistance at 25°C (5kΩ)
const float T_REF = 298.15;         // Reference temperature (25°C in Kelvin)
const float BETA = 3510.0;          // Beta value (B25/85 = 3510)
const float VCC = 3.3;              // ESP32 ADC reference voltage (3.3V)
const float ADC_CORRECTION = 0.626; // Correction factor for ADC non-linearity
const int NUM_SAMPLES = 10;         // Number of ADC samples to average

#define VREF 3.3       // ADC reference voltage
#define ADC_MAX 4095.0 // 12-bit ADC
#define RSERIES 700.0  // Calculated series resistor for pull-down
#define R1 10000.0     // 10kΩ NTC at 25°C
#define BETA1 3984.0   // Beta constant of NTC
#define BETA0 3950
#define T0 298.15 // Reference temp 25°C in Kelvin

// Optional calibration offset (degrees Celsius)
#define NTC_CALIB_OFFSET -10  // adjust this to calibrate temperature
#define NTC_CALIB_OFFSET1 -50 // adjust this to calibrate temperature

// ==== Function to read NTC temperature (Pull-down) ====
float readNTC_Pulldown(int pin)
{
  long sum = 0;
  for (int i = 0; i < 10; i++)
    sum += analogRead(pin);
  float adc = sum / 10.0;

  // Convert ADC to voltage
  float Vadc = VREF * adc / ADC_MAX;
  if (Vadc <= 0.0)
    return NAN;

  // Calculate NTC resistance
  float Rntc = RSERIES * (VREF / Vadc - 1.0);

  if (pin == MAG_ADC_TEMP)
  {
    // Temperature in Kelvin using Beta formula
    float tempK = 1.0 / ((1.0 / BETA0) * log(Rntc / R1) + (1.0 / T0));
    float tempC = tempK - 273.15 + NTC_CALIB_OFFSET1;
    float a = -0.0035618;
    float b = 1.1981;
    float c = -2.7246;
    float TEMPC = a * pow(tempC, 2) + b * tempC + c;
    return TEMPC;
  }

  else
  {

    // Temperature in Kelvin using Beta formula
    float tempK = 1.0 / ((1.0 / BETA1) * log(Rntc / R1) + (1.0 / T0));
    float tempC = tempK - 273.15 + NTC_CALIB_OFFSET;
    float TEMPC = 3.5581 * pow(tempC, 0.7107) - 5.5;
    return TEMPC;
  }
}
static bool  flag_Pumpind ;
uint16_t mlToDeciSecs(float target_ml, float health_factor)
{
    float runtime_sec = (target_ml - PUMP_OVERHEAD_ML) / PUMP_ML_PER_SEC;

    if (runtime_sec < 0.1f)
        runtime_sec = 0.1f;

    float deci = runtime_sec * PUMP_DECI_PER_SEC / health_factor;

    return (uint16_t)(deci + 0.5f);
}

uint16_t mlToDeciSecsRecipe(float target_ml, float health_factor)
{
    float runtime_sec = (target_ml - PUMP_RECIPE_OVERHEAD_ML) / PUMP_RECIPE_ML_PER_SEC;

    if (runtime_sec < 0.3f)
        runtime_sec = 0.3f;

    float deci = runtime_sec * PUMP_DECI_PER_SEC / health_factor;

    return (uint16_t)(deci + 0.5f);
}

void PumpStartDeciSecs(uint16_t deci_secs, uint8_t pump_mode)
{
    if (deci_secs == 0)
        deci_secs = 1;

    PumpRunDeciSecs = deci_secs;
    PumpRunMs = (uint32_t)PumpRunDeciSecs * 100UL;
    PumpStartMs = millis();

    if (pump_mode == PUMP_MODE_PURGE)
    {
        flag_PurgeOn = 1;
        flag_PumpOn = 0;

        Display_purge(1);
        Display_purge_mag(1);
        BLE_SendData("PURGE=ON");
    }
    else
    {
        flag_PumpOn = 1;
        flag_PurgeOn = 0;
        Display_pump_mag(1);
        Display_pump(1);
        BLE_SendData("PUMP=ON");
    }

    ledcWrite(Channel2, 250);
    ledcWrite(Channel3, 0);
}

void PumpStop()
{
    bool wasPurge = flag_PurgeOn;

    flag_PumpOn = 0;
    flag_PurgeOn = 0;
    flag_Pumpind = 0;

    PumpRunDeciSecs = 0;
    PumpRunMs = 0;

    ledcWrite(Channel2, 0);
    ledcWrite(Channel3, 0);

    Display_pump(0);
    Display_pump_mag(0);
    Display_purge(0);
    Display_purge_mag(0);

    if (wasPurge)
        BLE_SendData("PURGE=OFF");
    else
        BLE_SendData("PUMP=OFF");
}

void display_ind(SimpleMenu *_menu);
void display_mag(SimpleMenu *_menu);
void displayValue_(SimpleMenu *_menu);
void DisplayFunc_QuickStart_Ind();
void DisplayFunc_QuickStart_Mag();
void DisplayFunc_Volume_Ind();
void DisplayFunc_Volume_Mag();
void DisplayFunc_Info_Ind();
void DisplayFunc_Info_Mag();
void DisplayFunc_Back_Ind();
void DisplayFunc_Back_Mag();
void DisplayFunc_Recipe_Ind();
void DisplayFunc_Recipe_Mag();
void DisplayFunc_Back_Mag_del();
void DisplayFunc_Fry_Ind();
void DisplayFunc_Fry_Mag();
void DisplayFunc_Bake_Ind();
void DisplayFunc_Bake_Mag();
void DisplayFunc_Grill_Ind();
void DisplayFunc_Grill_Mag();
void DisplayFunc_Steam_Ind();
void DisplayFunc_Steam_Mag();
void DisplayFunc_Reheat_Ind();
void DisplayFunc_Reheat_Mag();
void DisplayFunc_Test_Mag();
void DisplayFunc_Test_Ind();
void ListRecipeFiles();
void ListLogFiles();
void HandleReadLog();
void DeleteLogFiles();
bool flag_DisplayFunc_Back_Mag = 0;
bool flag_DisplayFunc_Back_Ind = 0;
bool flag_DisplayFunc_Back_Mag_del = 0;
bool Spiffs_write_protected = 0;
bool magon_first = 0;
volatile bool fry_lid_close = 0;
volatile bool fry_stirrer_run = 0;
extern bool Spiffs_write_protected_ble;

#ifdef FRYING_DEVICE
SimpleMenu MainMenu_Ind[9] = {
    SimpleMenu("Start", DisplayFunc_QuickStart_Ind),
    SimpleMenu("Recipe", DisplayFunc_Recipe_Ind),
    SimpleMenu("Fry", DisplayFunc_Fry_Ind),
    SimpleMenu("Bake", DisplayFunc_Bake_Ind),
    SimpleMenu("Grill", DisplayFunc_Grill_Ind),
    SimpleMenu("Steam", DisplayFunc_Steam_Ind),
    SimpleMenu("Reheat", DisplayFunc_Reheat_Ind),
    SimpleMenu("Volume", DisplayFunc_Volume_Ind),
    SimpleMenu("Version", DisplayFunc_Info_Ind)};
#else
SimpleMenu MainMenu_Ind[8] = {
    SimpleMenu("Start", DisplayFunc_QuickStart_Ind),
    SimpleMenu("Recipe", DisplayFunc_Recipe_Ind),
    SimpleMenu("Bake", DisplayFunc_Bake_Ind),
    SimpleMenu("Grill", DisplayFunc_Grill_Ind),
    SimpleMenu("Steam", DisplayFunc_Steam_Ind),
    SimpleMenu("Reheat", DisplayFunc_Reheat_Ind),
    SimpleMenu("Volume", DisplayFunc_Volume_Ind),
    SimpleMenu("Version", DisplayFunc_Info_Ind)};
#endif

#ifdef FRYING_DEVICE
SimpleMenu MainMenu_Mag[9] = {
    SimpleMenu("Start", DisplayFunc_QuickStart_Mag),
    SimpleMenu("Recipe", DisplayFunc_Recipe_Mag),
    SimpleMenu("Fry", DisplayFunc_Fry_Mag),
    SimpleMenu("Bake", DisplayFunc_Bake_Mag),
    SimpleMenu("Grill", DisplayFunc_Grill_Mag),
    SimpleMenu("Steam", DisplayFunc_Steam_Mag),
    SimpleMenu("Reheat", DisplayFunc_Reheat_Mag),
    SimpleMenu("Volume", DisplayFunc_Volume_Mag),
    SimpleMenu("Version", DisplayFunc_Info_Mag)};
#else
SimpleMenu MainMenu_Mag[8] = {
    SimpleMenu("Start", DisplayFunc_QuickStart_Mag),
    SimpleMenu("Recipe", DisplayFunc_Recipe_Mag),
    SimpleMenu("Bake", DisplayFunc_Bake_Mag),
    SimpleMenu("Grill", DisplayFunc_Grill_Mag),
    SimpleMenu("Steam", DisplayFunc_Steam_Mag),
    SimpleMenu("Reheat", DisplayFunc_Reheat_Mag),
    SimpleMenu("Volume", DisplayFunc_Volume_Mag),
    SimpleMenu("Version", DisplayFunc_Info_Mag)};
#endif

#ifdef FRYING_DEVICE
SimpleMenu DispMenu_Ind(9, MainMenu_Ind);
SimpleMenu DispMenu_Mag(9, MainMenu_Mag);
#else
SimpleMenu DispMenu_Ind(8, MainMenu_Ind);
SimpleMenu DispMenu_Mag(8, MainMenu_Mag);
#endif
////////////////////////Display Menu Related Vars End///////////////////////

////////////////////////State Machine Related Vars///////////////////////
void SM_Func_Ind_Idle();
void SM_Func_Ind_PreQuickStart();
void SM_Func_Ind_QuickStartRun();
void SM_Func_Mag_Idle();
void SM_Func_Mag_PreQuickStart();
void SM_Func_Mag_QuickStartRun();
void SM_Func_Volume_Ind();
void SM_Func_Volume_Mag();
void SM_Func_Info_Ind();
void SM_Func_Info_Mag();
void SM_Func_RecipeSel();
void SM_Func_RecipeIngredients();
void SM_Func_RecipeCooking();
void SM_Func_FryCooking();
void SM_Func_QuickFry();
void SM_Func_Bake();
void SM_Func_Steam();
void SM_Func_Grill();
void SM_Func_Reheat();
void SM_Func_PreThreshold();
void SM_Func_Threshold();
void SM_Func_Test();

StateMachine statMachine_Ind = StateMachine();
StateMachine statMachine_Mag = StateMachine();

State *sm_ind_idle = statMachine_Ind.addState(&SM_Func_Ind_Idle);
State *sm_ind_prequickstart = statMachine_Ind.addState(&SM_Func_Ind_PreQuickStart);
State *sm_ind_quickstartrun = statMachine_Ind.addState(&SM_Func_Ind_QuickStartRun);
State *sm_ind_volume = statMachine_Ind.addState(&SM_Func_Volume_Ind);
State *sm_ind_info = statMachine_Ind.addState(&SM_Func_Info_Ind);
State *sm_ind_recipesel = statMachine_Ind.addState(&SM_Func_RecipeSel);
State *sm_ind_recipeingredients = statMachine_Ind.addState(&SM_Func_RecipeIngredients);
State *sm_ind_recipecooking = statMachine_Ind.addState(&SM_Func_RecipeCooking);
State *sm_ind_fry = statMachine_Ind.addState(&SM_Func_QuickFry);
State *sm_ind_frycooking = statMachine_Ind.addState(&SM_Func_FryCooking);
State *sm_ind_bake = statMachine_Ind.addState(&SM_Func_Bake);
State *sm_ind_steam = statMachine_Ind.addState(&SM_Func_Steam);
State *sm_ind_grill = statMachine_Ind.addState(&SM_Func_Grill);
State *sm_ind_Reheat = statMachine_Ind.addState(&SM_Func_Reheat);
State *sm_mag_idle = statMachine_Mag.addState(&SM_Func_Mag_Idle);
State *sm_mag_prequickstart = statMachine_Mag.addState(&SM_Func_Mag_PreQuickStart);
State *sm_mag_quickstartrun = statMachine_Mag.addState(&SM_Func_Mag_QuickStartRun);
State *sm_mag_volume = statMachine_Mag.addState(&SM_Func_Volume_Mag);
State *sm_mag_info = statMachine_Mag.addState(&SM_Func_Info_Mag);
State *sm_mag_recipesel = statMachine_Mag.addState(&SM_Func_RecipeSel);
State *sm_mag_recipeingredients = statMachine_Mag.addState(&SM_Func_RecipeIngredients);
State *sm_mag_recipecooking = statMachine_Mag.addState(&SM_Func_RecipeCooking);
State *sm_mag_frycooking = statMachine_Mag.addState(&SM_Func_FryCooking);
State *sm_mag_fry = statMachine_Mag.addState(&SM_Func_QuickFry);
State *sm_mag_bake = statMachine_Mag.addState(&SM_Func_Bake);
State *sm_mag_steam = statMachine_Mag.addState(&SM_Func_Steam);
State *sm_mag_grill = statMachine_Mag.addState(&SM_Func_Grill);
State *sm_mag_Reheat = statMachine_Mag.addState(&SM_Func_Reheat);
State *sm_mag_prethreshold = statMachine_Mag.addState(&SM_Func_PreThreshold);
State *sm_ind_prethreshold = statMachine_Ind.addState(&SM_Func_PreThreshold);
State *sm_mag_threshold = statMachine_Mag.addState(&SM_Func_Threshold);
State *sm_ind_threshold = statMachine_Ind.addState(&SM_Func_Threshold);
State *sm_mag_test = statMachine_Mag.addState(&SM_Func_Test);
State *sm_ind_test = statMachine_Ind.addState(&SM_Func_Test);

enum machineState
{
  IDLE,
  RUNNING,
  COMPLETED
};
typedef struct
{
  uint8_t ind_power;            // Initial induction power
  uint16_t ind_time;            // Initial induction time (seconds)
  uint8_t mag_power;            // Initial magnetron power
  uint16_t mag_time;            // Initial magnetron time (seconds)
  uint16_t ind_power_drop_time; // Time after which magnetron power drops (seconds)
  uint8_t ind_power_after_drop; // Magnetron power after drop
} MenuPowerTime;

MenuPowerTime menu_settings[8] = {
    // 0: Start
    {100, 240, 100, 240, 40, 40}, // Reusing provided values for QuickStart
    // 1: Recipe
    {0, 0, 0, 0, 0, 0}, // No power/time for Recipe selection
    // 2: Bake
    {50, 360, 100, 360, 0, 0}, // Induction 50%, Magnetron 100%, 6 min, no power drop
    // 3: Grill
    {40, 180, 100, 180, 90, 25}, // Reusing provided values for Grill
    // 4: Steam
    {70, 180, 100, 180, 40, 40}, // Reusing provided values for Steam
    // 5: Reheat
    {40, 120, 100, 120, 50, 30}, // Derived from provided pattern for Reheat
    // 6: Volume
    {0, 0, 0, 0, 0, 0}, // No power/time for Volume adjustment
    // 7: Version
    {0, 0, 0, 0, 0, 0} // No power/time for Version info
};
int Machine_CurrentState = IDLE;

// stirrer
#define Low 205 // rotate stirrer at much slower speed then increase the value but not more than 230
#define Med 175
#define High 140
#define Vhigh 95
const int freq = 20000; // 30000
// const int freq = 30000;
const int Channel = 0, Channel1 = 1, Channel2 = 2, Channel3 = 3;
const int resolution = 8;
// Encoder Values
int LastEncVal_Ind = 0, LastEncVal_Mag = 0;

// flags for Interrupt
volatile bool flag_ButIndDet = 0, flag_ButMagDet = 0, Enc_Timechg = 0;
volatile bool flag_ButLongPressIndDet = 0, flag_ButLongPressMagDet = 0;
volatile bool flag_ButDoublePressIndDet = 0, flag_ButDoublePressMagDet = 0;

static u8_t timePOS_IND = 0, timeNOS_IND = 0, timePOS_MAG = 0, timeNOS_MAG = 0;
volatile bool flag_IntButDet_Ind = 0, flag_IntButDet_Mag = 0;

// Debounce Vars
unsigned long ms_tick_ButInd = 0, ms_tick_ButMag = 0;

// Flag to Disble display update from Menu Library
bool flag_DispUpdateDisable_Mag = 0, flag_DispUpdateDisable_Ind = 0;

// Quick Start Time Secs Varibale
volatile uint16_t QuickStartSecs_Ind = 0, QuickStartSecs_Mag = 0;
volatile bool quick_pan_detect = 0;

// If quickstart is running or not
volatile bool flag_QuickStartRunning_Mag = 0, flag_QuickStartRunning_Ind = 0, grill_start = 0;

// If Fry start is running or not
volatile bool flag_FryStartRunning_Mag = 0, flag_FryStartRunning_Ind = 0;
volatile bool flag_FryStartCompleted = 0;
volatile uint16_t FryStartSecs_Ind = 0, FryStartSecs_Mag = 0;

// Quickstart Run Ind Power Adj or Time Adj
volatile bool flag_QuickStartInd_PowerOrTime = 1;

// If quickstart is completed or not
volatile bool flag_QuickStartCompleted_Mag = 0, flag_QuickStartCompleted_Ind = 0;

// If quickstart is completed or not
volatile bool flag_QuickStartPause_Mag = 0, flag_QuickStartPause_Ind = 0;

// HW Timer
hw_timer_t *hwtimer = NULL;
bool flag_voltagecheck = 0;
bool flag_voltageerror = 0;
bool flag_ButIndLongPressActive = 0, flag_ButMagLongPressActive = 0;
unsigned long mstick_ButIndDet = 0, mstick_ButMagDet = 0;
bool flag_ButIndDoublePressActive = 0, flag_ButMagDoublePressActive = 0;
unsigned long mstick_ButIndDetDouble = 0, mstick_ButMagDetDouble = 0;

// Ind Power
uint8_t Ind_Power;
uint8_t Backup_Ind_power = 0;
uint8_t Last_Ind_Power = 0;
#ifdef DUBAI_DEVICE
uint8_t Prev_Ind_Power = 0;
extern bool INDUCTION_STATE;
#endif
float Mag_cur = 0;

uint32_t MagOn_Tick = 0;

// Flag to Indicate from Which Going into Recipe Selection Menu
bool flag_RecipeSelfromInd = 0;
bool flag_RecipeSelfromMag = 0;
bool flag_RecipeSelfromBle = 0;
bool flag_FryselfromInd = 0;
bool flag_FryselfromMag = 0;
uint8_t Quickfrymode = 0;
// Flag to indicate Recipe Mode is Choosen
bool flag_RecipeInMode = 0;
bool flag_FryInMode = 0;
bool flag_volume = 0; // flag to indicate volume mode is choosen
volatile uint8_t update_data = 0;
uint16_t fry_power_saving_time = 1800;
// flag in recipe keep warm time
volatile bool idle = 0;

// If Recipe Instruction is running or not
volatile bool flag_RecipeInstructionRunning_Mag = 0, flag_RecipeInstructionRunning_Ind = 0;

// If Recipe Instruction is completed or not
volatile bool flag_RecipeInstructionCompleted_Mag = 0, flag_RecipeInstructionCompleted_Ind = 0;

// If Recipe cooking completed and not went on next cooking instruction or finished cooking but no user response
volatile bool flag_RecipeInstruction_idle = 0;

// Recipe Instrucion Start Time Secs Varibale
volatile uint16_t RecipeInstructionSecs_Ind = 0, RecipeInstructionSecs_Mag = 0, RecipeInstructionSecs_Idle = 0;

uint8_t POGO_PINS[3] = {POGO_1, POGO_2, POGO_3};

// Ble Related Flags
bool BLE_Connected = false;
bool BLE_StateChanged = 0;
char blename[60] = {0};
volatile bool flag_BleButtonPressed = 0, flag_BleButLongPressIndDet = 0;
bool flag_BleMagPause = 0;
bool flag_BleMagStart = 0;
bool flag_BleStatus = 0;
bool flag_BleIndPause = 0;
bool flag_BleIndStart = 0;

bool flag_BleQuickStart_Start_FRY = 0;
bool flag_BleQuickStart_Stop_FRY = 0;
bool flag_BleQuickStart_Pause_FRY = 0;
bool flag_BleQuickStart_Resume_FRY = 0;
bool flag_BleQuickStart_Start_Mag = 0;
bool flag_BleQuickStart_Start_Ind = 0;
bool flag_BleQuickStart_Stop_Mag = 0;
bool flag_BleQuickStart_Stop_Ind = 0;

bool flag_BleProcessTimeChanged_Mag = 0;
bool flag_BleProcessTimeChanged_Ind = 0;

int16_t BleProcessTimeValue_Mag = 0;
int16_t BleProcessTimeValue_Ind = 0;
/// @brief fast encoder
static uint16_t Enc_count = 0;
uint8_t enc_fastposind = 0, enc_fastnegind = 0, enc_fastposmag = 0, enc_fastnegmag = 0;
//// Mag On and Power Related Vars
bool flag_MagOn = 0;
uint8_t MagOnSec = 0;
uint8_t Mag_Power;
volatile bool flag_IndPowerChanged = 0;
bool flag_MagError_UNDCURR = 0;
bool manual_mode = 0, warm_time = 1, wait_time = 1, mag_severity = 0;
bool flag_ProcessBusy = 0, flag_ProcessPauseMag = 0, flag_ProcessPauseInd = 0;
static bool stir_on = 0, stir_off = 0;
uint8_t err_no = 0, errcount = 0, errgen = 0;
uint64_t time_sec = 0;
uint16_t time_diff = 0;
bool Threshold_temp_fry_Check = false;
unsigned long lastCheckTime = 0;
const unsigned long checkInterval = 5000;
extern bool device_upld_file;
char ble_recipename[40] = "";
bool should_auto_resume = false;
bool skip_ingredients = false;
int instructionindex = 0;
int indElapsedTime = 0;
int magElapsedTime = 0;
char last_recipe_name[50] = {0}; // To store the recipe name from the log
// recipe_Ingredients_ struct_recipeIngredients[MAX_RECIPE_INGREDIENTS];

bool flag_ThermalProtection = false;
bool thermalProtection_StartTime = 0;
bool thermalProtection_StartTime_completed = 0;
volatile uint16_t THERMAL_COOLDOWN_TIME = 0; // 15 minutes in milliseconds
const float TEMP_THRESHOLD = 110.0;          // Temperature threshold in Celsius
uint32_t lastDisplayedSecs = 0;              // Track last displayed second to ensure smooth countdown

struct ThermalProtectionState
{
  bool isActive;
  uint16_t remainingTime; // in seconds
};

#define ADC_AVG_COUNT 100

typedef struct adc_read_
{
  uint16_t readings[ADC_AVG_COUNT];
  uint16_t readIndex;
  uint32_t total;
  uint16_t avg;
};

adc_read_ struct_ADCPump1, struct_ADCPump2;

PinButton indButton(BUTTON_IND);
PinButton magButton(BUTTON_MAG);

enum MagErrors
{
  MagError_OK,
  MagError_LEFT_ADJ,
  MagError_CENTER_ADJ,
  MagError_RIGHT_ADJ,
  MagError_ALIGNMENT, // when multi pogo
  MagError_LID_OPEN,  // when multi pogo + limit
  MagError_NOPAN,     // Limit ok but multi pogo error
  // MagError_UNDCURR,   // Low Current Drain
};
enum IndErrors
{

};
// ISR of Buttons
void isr_button_ind();
void isr_button_mag();

// Task to Update Display
void Display_Update_Task();

// Init Hw Timer
void Init_HWTimer();

// Check Button Interrupts
void CheckButInt();
void Check_Directories();
void Read_RecipesAvailable();
void SPIFFS_AddRecipeToIndex(const char *recipeName);
void Delete_AllRecipes();

// Read All Data of Recipe file into Buffer
void Recipe_ReadFileIntoBuf(uint8_t index);
bool Recipe_ReadFileIntoBufname(char *);
void Recipe_ParseJSON();

// Show Update Display with Menu
void Display_ShowMenu();

// Check if Pogo Pins are ok
/*
return enum MagErrors
*/
uint8_t Check_LimitandPogoPins();
uint8_t Check_Limit();
void openfile();
void ReadLastRecipeLog();
void HandleAutoResume();
void BLE_RecipeSelCallback(char *data);
void BLE_IndQuickStartCallback();
void BLE_FryQuickStartCallback();
void BLE_MagQuickStartCallback();
void FetchCurStatusOfDevice(char *);
void Mag_On();
void Mag_Off();
void Nvs_Errcountupdate(uint8_t, uint8_t, uint8_t);
ThermalProtectionState Nvs_ThermalProtectionHandler(ThermalProtectionState newState, bool save);
int16_t Nvs_VolumeHandler(int16_t newVolume, bool save);
void Nvs_geterrcount();
void Nvs_updatename(char *);
// void StirrerOn(uint8_t Secs);
void StirrerOn();
void StirrerOff();

void PumpOn(uint8_t Secs);
void PumpOff();
void ADCRead_Task();
/// @brief stirrer pump thermal defination

bool flag_StirrerOn = 0;
volatile bool dispstirrer = 0;
uint8_t StirrerRunSecs = 0, StirrerRunSecs_Tick = 0, Stirrer_backrun = 0, Stirrer_fwdrun = 0;
uint8_t Pump_On_Count = 0;
char stir_mode[20] = {0};
uint16_t PumpRunSecs = 0, PumpRunSecs_Tick = 0;
uint16_t PumpRunSecs_purge = 0;
uint32_t speed_stirrer = 0;
bool flag_buttonstirrer = 0;
uint16_t Threshold_temp = 180;
uint16_t Threshold_temp_fry = 180;
bool fwd = 0, stir_fwd = 0, stir_rev = 0, stir_stop = 0, stir_pause = 0, stir_reset = 0, recoverythershold = 0;
/// for Testing mag adc ///

void ntc_read(uint8_t);

const int sensorIn = 4; // pin where the OUT pin from sensor is connected on Arduino
int mVperAmp = 200;     // this the 5A version of the ACS712 -use 100 for 20A Module and 66 for 30A Module
int Watt = 0;
double Voltage = 0;
double VRMS = 0;
double AmpsRMS = 0;
bool useSDCard = false;
extern WebServer *otaServer;
extern uint32_t size_data, write_data;
extern bool deviceConnected, start_wifi_pending;
void checkSDCard()
{
  useSDCard = false;

  SD_MMC.end();
  delay(100);

  if (SD_MMC.begin("/sdcard", true))
  {
    if (SD_MMC.cardType() != CARD_NONE)
    {
      useSDCard = true;
      Serial.println("SD Card mounted - recipes/audio from SD card");
      return;
    }
  }

  SD_MMC.end();
  Serial.println("SD Card not available - recipes/audio from SPIFFS");

  if (!SPIFFS.begin(true))
  {
    Serial.println("SPIFFS Mount Failed!");
  }
  else
  {
    Serial.println("SPIFFS mounted");
  }
}
void setup()
{
  int8_t RXD2 = 10, TXD2 = 11;
  Serial.setTxBufferSize(2048);
  Serial1.setTxBufferSize(512);
  Serial1.setRxBufferSize(8192);
  Serial.begin(115200);
#ifdef DEBUG_ENABLE
  Debug::begin(115200); // Initialize debug communication
  Debug::enable();
#endif
  esp_log_level_set("sdmmc_common", ESP_LOG_ERROR);
  esp_log_level_set("vfs_fat_sdmmc", ESP_LOG_ERROR);

#ifdef POGO_PIN_USED
  pinMode(47, INPUT_PULLDOWN);
#endif
  pinMode(COIL_FAN, OUTPUT);
  digitalWrite(COIL_FAN, HIGH);
  pinMode(BUTTON_IND, INPUT);
  pinMode(BUTTON_MAG, INPUT);
  pinMode(LIMIT_1, INPUT_PULLDOWN);
  pinMode(MAG_PIN, OUTPUT);
  pinMode(STIRRER_FAULT, INPUT);
  digitalWrite(MAG_PIN, LOW);
  ledcSetup(Channel, freq, resolution);
  ledcSetup(Channel1, freq, resolution);
  ledcSetup(Channel2, freq, resolution);
  ledcSetup(Channel3, freq, resolution);
  ledcAttachPin(PUMP1_PIN, Channel);
  ledcAttachPin(PUMP2_PIN, Channel1);
  ledcAttachPin(POGO_3, Channel2);
  ledcAttachPin(POGO_2, Channel3);
  analogSetPinAttenuation(Stirrer_curr, ADC_11db);
  analogSetPinAttenuation(MAG_ADC, ADC_11db);
  analogSetPinAttenuation(MAG_ADC_TEMP, ADC_11db);
  analogSetPinAttenuation(ntc_transformer, ADC_11db);
  analogSetPinAttenuation(ntc_magnetron, ADC_11db);
  Nvs_geterrcount();
  Init_HWTimer();
  Init_BLE();
  Init_UART();
  Init_Displays();
  Init_Encoders();
  Debug::println("inddefine");
  checkSDCard();
  Check_Directories();
  InitializeAudioSystem();
  Init_AudioController();
  Volume = Nvs_VolumeHandler(0, false);
  Init_IndController();
  IndController_SetPower(Ind_Power);

  if (!rtc.begin())
  {
    Serial.println("RTC begin failed");
  }

  struct timeval tv;
  DateTime time = rtc.now();
  tv.tv_sec = time.unixtime();
  tv.tv_usec = 0;
  day = time.day();
  month = time.month();
  year = time.year();
  Serial.printf("rtcex= %d \n rtcin =%d day=%d month=%d year=%d\n ", time.unixtime(), tv.tv_sec, day, month, year);
  settimeofday(&tv, NULL);

  // sdcard init

  /*SD card init*/
  // SD_Card_init();
  /*RTC init*/

  // SD_Card_init();
  // FTPServer_init();
  /*clear logs*/

  Log_execution.Cooking_mode = 0;
  Log_execution.Ingredient_mode = 0;
  Log_execution.recipe_mode = 0;
  Log_execution.quick_run_ind = 0;
  Log_execution.quick_run_mag = 0;

  DispMenu_Ind.begin(display_ind, displayValue_);
  DispMenu_Mag.begin(display_mag, displayValue_);
  Read_RecipesAvailable();
  if (useSDCard)
  {
    ReadLastRecipeLog();
  }
  ThermalProtectionState state = Nvs_ThermalProtectionHandler({false, 0}, false);

  if (state.isActive && state.remainingTime > 0)
  {
    Debug::printf("RESUMING THERMAL PROTECTION - %d seconds remaining\n", state.remainingTime);

    // Restore thermal protection state
    flag_ThermalProtection = true;
    THERMAL_COOLDOWN_TIME = state.remainingTime;

    // Display recovery mode
    drawMultiLineString(DISP_IND, "", "Mode", "Recovery");
    drawMultiLineString(DISP_MAG, "", "Mode", "Recovery");
    Display_PrintTimeMin(DISP_MAG, THERMAL_COOLDOWN_TIME);
    Display_PrintTimeMin(DISP_IND, THERMAL_COOLDOWN_TIME);

    // Send notification to BLE
    BLE_SendData("THERMAL_PROTECTION=RESUMED");

    // Transition DIRECTLY to threshold state (skip prethreshold)
    statMachine_Mag.transitionTo(sm_mag_threshold);
    statMachine_Ind.transitionTo(sm_ind_threshold);

    // Start the countdown timer
    thermalProtection_StartTime = true;
  }
  else
  {
    Debug::println("No active thermal protection found");
  }
  Serial.printf("rtcex= %d \n rtcin =%d day=%d month=%d year=%d\n ", time.unixtime(), tv.tv_sec, day, month, year);
}

/*
Main While loop
checking ot update
update idle status every one minute
statemachine run current function
stirrer and pump rotation
temp sensor reading
*/

void loop()
{

  if (ota_requested)
  {
    ota_requested = false;
    ota_mode = true;
    // Now safe to start WiFi OTA (I2C is stopped inside startWifiOTA())
    startWifiOTA();
  }
  if (ota_mode)
  {
    if (otaServer != nullptr)
    {
      otaServer->handleClient();
    }
    yield();
    delay(10); // 10 ms tick — plenty for OTA throughput, low CPU overhead
    return;    // <-- DO NOT let any code below this run during OTA
  }

  HandleAutoResume();
  updateEncoderInd();
  updateEncoderMag();
  UARTController_Task();
  // Storage is selected once during setup.
  // Do not remount SD/SPIFFS repeatedly while cooking/audio/recipe transfer is active.
  if (Serial.available() > 0)
  {
    char command = Serial.read();
    switch (command)
    {
    case '1': // Enable debugging
      Debug::enable();
      Serial.println("Debugging enabled");
      break;
    case '0': // Disable debugging
      Debug::disable();
      Serial.println("Debugging disabled");
      break;
    case 's': // Show current debug status
      Serial.print("Debugging is currently ");
      Serial.println(Debug::isEnabled() ? "enabled" : "disabled");
      break;
    default:
      Serial.println("Unknown command. Use '1' to enable, '0' to disable, 's' to check status.");
      break;
    }
  }
  static bool stirrer_check = 0, blepump = 0, onstir = 0;
  static bool error = 0;
  static uint16_t send_count = 0;
  static bool wifistat = 0;
  static uint32_t data = 0;

  /*Update log at every 1 sec in idle mode*/
  if (OTA_update == 0)
  {
    if (millis() - data >= 30000 && log_start == 0 && flag_ftpserveron == 0)
    {
      if (IsDeviceBusy() == true)
      {
      }
      else if (Log_execution.Cooking_mode == 1 || Log_execution.Fry_mode == 1 || Log_execution.quick_run_ind == 1 || Log_execution.quick_run_mag == 1)
      {
      }
      else
      {
        UpdateLog(0, 0, 0);
      }
      data = millis();
    }
    if (ble_recvfile == 1)
    {
      openfile();
      ble_recvfile = 0;
    }
    if (log_start == 1)
    {
      // list_file();
      read_file1();
      log_start = 0;
      delay(100);
    }

    /*list log file in sd card*/
    if (list_file == 1)
    {

      ls_file();
      list_file = 0;
      delay(100);
    }
    if (list_recipes == 1)
    {
      ListRecipeFiles();
      list_recipes = 0;
      delay(100);
    }
    if (list_logs == 1)
    {
      ListLogFiles();
      list_logs = 0;
      delay(100);
    }
    if (readlog_start)
    {
      HandleReadLog();
      readlog_start = false; // reset
    }
    if (test_run == 1)
    {
      DisplayFunc_Test_Ind();
      delay(100);
    }
    else if (delete_log == 1)
    {
      DeleteLogFiles();
      delete_log = 0;
      delay(100);
    }

    if (log_start == 0 && list_file == 0)
    {
      /*FTP Server */
      if (wifistat == 0 && flag_ftpserveron == 1)
      {
        FTPServer_init();
        wifistat = 1;
        if (WiFi.status() == WL_CONNECTED)
        {
          char command[100] = {0};
          sprintf(command, "HOST=%s", WiFi.localIP().toString().c_str());
          BLE_SendData(command);
        }
      }
      else if (wifistat == 1 && flag_ftpserveron == 0)
      {
        wifistat = 0;
        FTPServer_deinit();
        memset(WiFi_ssid, 0, sizeof(WiFi_ssid));
        memset(WiFi_password, 0, sizeof(WiFi_password));
        Read_RecipesAvailable();
      }
      if (flag_ftpserveron == 1)
      {
        if (WiFi.status() == WL_CONNECTED)
        {
          // Debug::println("do nothing");
          ftpSrv.handleFTP();
          delay(1);
        }
        else
        {
          static uint8_t count = 0;
          Debug::println("not connected");
          if (count == 10)
          {
            flag_ftpserveron = 0;
            count = 0;
          }
          count++;
          delay(1000);
        }
      }
      /* Main On2cook implementation*/
      if (OTA_update == 0 && flag_ftpserveron == 0)
      {
        delay(9);
        CheckButInt();
        delay(5);
        statMachine_Ind.run();
        statMachine_Mag.run();
        /* updating recipe list after recipe uploaded to device from ble Application*/
        if (device_upld_file == 1)
        {
          delay(10);

          // If recipe was uploaded while SD card is not available, keep its name
          // in a small SPIFFS index. SPIFFS directory listing is not reliable
          // for virtual folders like /recipe/.
          if (!useSDCard && on2cook_para.recipename[0] != '\0')
          {
            SPIFFS_AddRecipeToIndex(on2cook_para.recipename);
          }

          device_upld_file = 0;
          Read_RecipesAvailable();
        }

        if (flag_DisplayFunc_Back_Ind)
        {
          DispMenu_Ind.back();
          flag_DisplayFunc_Back_Ind = 0;
        }
        if (flag_DisplayFunc_Back_Mag_del)
        {
          flag_DisplayFunc_Back_Mag_del = 0;
          Delete_AllRecipes();
          Read_RecipesAvailable();
        }
        if (flag_DisplayFunc_Back_Mag)
        {
          DispMenu_Mag.back();
          flag_DisplayFunc_Back_Mag = 0;
        }

        /*updating recipe list after Recipe delete from device from ble Application*/
        if (flag_BleRecipe_delete)
        {
          flag_BleRecipe_delete = 0;
          Read_RecipesAvailable();
        }

        Display_Update_Task();
        AudioController_Task();

        /*Update ble symbol on screen  */
        if (BLE_StateChanged)
        {
          if (Log_execution.Cooking_mode == 1)
          {
            if (RecipeInstructionSecs_Ind > 0 && RecipeInstructionSecs_Mag == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
            {
              Display_PrintBleSymbol(DISP_IND);
              String data = "OFF";
              Display_PrintMenu(DISP_MAG, (String) "OFF");
            }
            else if (RecipeInstructionSecs_Ind == 0 && RecipeInstructionSecs_Mag > 0)
              Display_PrintBleSymbol(DISP_MAG);
            else if (RecipeInstructionSecs_Idle > 0 && RecipeInstructionSecs_Ind == 0 && RecipeInstructionSecs_Mag == 0)
              Display_PrintBleSymbol(DISP_IND);
            else
            {
              Display_PrintBleSymbol(DISP_IND);
              Display_PrintBleSymbol(DISP_MAG);
            }
          }
          else if (Log_execution.Ingredient_mode == 1)
          {
            Display_PrintIngredient(DISP_MAG, cur_ingre_sel_index + 1, recipeIngredients_counts, struct_recipeIngredients[cur_ingre_sel_index].title);
            Display_PrintWeight(DISP_IND, struct_recipeIngredients[cur_ingre_sel_index].weight);
          }
          else if (Log_execution.Fry_mode == 1)
          {
            if (flag_FryStartRunning_Ind)
            {
              Display_PrintBleSymbol(DISP_IND);
            }
            if (flag_FryStartRunning_Mag)
            {
              Display_PrintBleSymbol(DISP_MAG);
            }
          }
          else
          {
            if (QuickStartSecs_Ind > 0 && QuickStartSecs_Mag == 0)
            {
              Display_PrintBleSymbol(DISP_IND);
              delay(10);
              SimpleMenu *cur_mag = DispMenu_Mag.next(0);
              if (cur_mag != NULL)
              {
                Display_PrintMenu(DISP_MAG, cur_mag->name);
              }
              Debug::println("ind>0 mag==0");
            }
            if (QuickStartSecs_Mag > 0 && QuickStartSecs_Ind == 0)
            {
              Display_PrintBleSymbol(DISP_MAG);
              delay(10);
              SimpleMenu *cur_Ind = DispMenu_Ind.next(0);
              if (cur_Ind != NULL)
              {
                Display_PrintMenu(DISP_IND, cur_Ind->name);
              }
              Debug::println("mag>0 ind==0");
            }
            if (QuickStartSecs_Ind == 0 && QuickStartSecs_Mag == 0)
            {
              Display_PrintBleSymbol(DISP_IND);
              Display_PrintBleSymbol(DISP_MAG);
            }
            Debug::printf("%d %d \n", QuickStartSecs_Ind, QuickStartSecs_Mag);
          }

          BLE_StateChanged = 0;
          if (BLE_Connected)
          {
            Debug::println("ble_connected");
          }
          else
          {
            Debug::println("ble_disconnected");
          }
        }

        /*stirrer on/off logic */
        /*stirrer on/off logic */
        if (Check_LimitandPogoPins() == 0 && flag_buttonstirrer == 0 && ((flag_RecipeInstructionRunning_Mag || flag_RecipeInstructionRunning_Ind) || (flag_QuickStartRunning_Mag || flag_QuickStartRunning_Ind)))
        {
          // EmptyDetectMag();
          //  if (statMachine_Ind.currentState == sm_ind_grill->index ||
          //      statMachine_Mag.currentState == sm_mag_grill->index)
          //  {
          //    flag_StirrerOn = 0;
          //    speed_stirrer = 0;
          //    StirrerOff();
          //    dispstirrer = 0;
          //    Display_stirrer(0);
          //    Display_stirrer_mag(0);
          //    strcpy(stir_mode, "OFF");
          //    BLE_SendData("STIRRER=OFF");
          //  }

          if (onstir == 0)
          {
            // printf("speed_stirrer=%d flag_RecipeInMode =%d \n",speed_stirrer,flag_RecipeInMode);
            if (speed_stirrer > 0 && (flag_RecipeInstructionRunning_Mag || flag_RecipeInstructionRunning_Ind))
            {
              dispstirrer = 1;
              flag_StirrerOn = 1;
              onstir = 1;
              stir_fwd = 1;
              Stirrer_fwdrun = random(2, 4);
            }
            else if (speed_stirrer == 0 && (flag_RecipeInstructionRunning_Mag || flag_RecipeInstructionRunning_Ind))
            {
            }
            else
            {
              dispstirrer = 1;
              flag_StirrerOn = 1;
              onstir = 1;
              stir_fwd = 1;
              speed_stirrer = Med;
              Stirrer_fwdrun = random(2, 4);
              strcpy(stir_mode, "MED");
              BLE_SendData("STIRRER=ON,MED");
            }
          }
        }
        else
        {
          if (fry_stirrer_run == 0)
          {
            onstir = 0;
            // digitalWrite(6,LOW);
            // delay(20);
            // digitalWrite(6,HIGH);
            ledcWrite(Channel, 0);
            ledcWrite(Channel1, 0);
            stir_stop = 1;
          }
        }

        /*Quick start Microwave  from ble application*/
        if (flag_BleQuickStart_Start_Mag == 1)
        {
          wait_time = 1;
          warm_time = 1;
          flag_BleQuickStart_Start_Mag = 0;
          if (Log_execution.Cooking_mode == 0 && Log_execution.Fry_mode == 0 && Log_execution.Ingredient_mode == 0 && Log_execution.quick_run_mag == 0)
            BLE_MagQuickStartCallback();
        }

        /*Quick start Induction from ble application*/
        if (flag_BleQuickStart_Start_Ind == 1)
        {
          wait_time = 1;
          warm_time = 1;
          flag_BleQuickStart_Start_Ind = 0;
          if (Log_execution.Cooking_mode == 0 && Log_execution.Fry_mode == 0 && Log_execution.Ingredient_mode == 0 && Log_execution.quick_run_ind == 0)
            BLE_IndQuickStartCallback();
        }
        if (flag_BleQuickStart_Start_FRY == 1)
        {
          Debug::println("FRY");
          flag_BleQuickStart_Start_FRY = 0;
          if (Log_execution.Cooking_mode == 0 && Log_execution.quick_run_mag == 0 && Log_execution.Ingredient_mode == 0 && Log_execution.quick_run_ind == 0)
            BLE_FryQuickStartCallback();
        }

        /*Time change send to ble application*/
        if (Enc_Timechg == 1)
        {
          if (Enc_count >= 100)
          {
            char data[70] = "";
            sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
            Debug::println(data);
            BLE_SendData(data);
            Enc_count = 0;
            Enc_Timechg = 0;
          }
          Enc_count++;
        }

        // Clear All Button Interrupts
        {
          flag_ButIndDet = 0;
          flag_ButMagDet = 0;
          flag_ButLongPressIndDet = 0;
          flag_ButLongPressMagDet = 0;
          flag_ButDoublePressMagDet = 0;
          flag_ButDoublePressIndDet = 0;
        }

        /*Recipe selection from ble application*/
        if (flag_RecipeSelfromBle == 1)
        {
          flag_RecipeSelfromBle = 0;
          BLE_RecipeSelCallback(ble_recipename);
          memset(ble_recipename, 0, sizeof(ble_recipename));
        }

        /*current status to ble application on reconnection */
        if (flag_BleStatus == 1)
        {
          flag_BleStatus = 0;
          char data[150] = "";
          FetchCurStatusOfDevice(data);
          Debug::println(data);
          BLE_SendData(data);
        }

        /* Stirrer fwd/rev */
        if (stir_fwd == 1)
        {
          ledcWrite(Channel, 254);
          ledcWrite(Channel1, speed_stirrer);
          Stirrer_backrun = random(1, 4);
          stir_fwd = 0;
        }
        else if (stir_pause == 1)
        {
          stir_pause = 0;
          ledcWrite(Channel, 0);
          ledcWrite(Channel1, 0);
        }
        else if (stir_rev == 1)
        {
          ledcWrite(Channel, speed_stirrer);
          ledcWrite(Channel1, 254);
          Stirrer_fwdrun = random(1, 4);
          stir_rev = 0;
        }
        else if (stir_stop == 1)
        {
          stir_stop = 0;
          fwd = 0;
          ledcWrite(Channel, 0);
          ledcWrite(Channel1, 0);
        }

        /*NTC Sensor Reading*/

        ntc_read(MAG_ADC_TEMP);

        float temp_magnetron = readNTC_Pulldown(ntc_magnetron);
        float temp_transformer = readNTC_Pulldown(ntc_transformer);
        float temp_ambient = readNTC_Pulldown(MAG_ADC_TEMP);

        if (!flag_ThermalProtection && temp_transformer > TEMP_THRESHOLD)
        {
          flag_ThermalProtection = true;

          Debug::printf("THERMAL PROTECTION TRIGGERED - Transformer temp: %.2f°C\n", temp_transformer);

          statMachine_Mag.transitionTo(sm_mag_prethreshold);
          statMachine_Ind.transitionTo(sm_ind_prethreshold);
        }

        static unsigned long old_time = 0;
        if ((millis() - old_time) > 1000)
        {
          // old_time = millis();
          // Debug::print(" Transformer: ");
          // Debug::print(temp_transformer);
          // Debug::print(" Magnetron: ");
          // Debug::print(temp_magnetron);
          // Debug::print(" Ambient_Temp: ");
          // Debug::print(temp_ambient);
          // Debug::print(" Glass_temp: ");
          // Debug::print(Indcontroller_GlassTemp());
          // Debug::print(" ind voltage: ");
          // Debug::print(on2cook_para.Induction_voltage);
          // Debug::print(" Ind_Current: ");
          // Debug::print(Indcontroller_IndCurr());
          // Debug::print(" Mag_Current: ");
          // Debug::println(Mag_cur);
        }
        /* PUMP */
        if (flag_PumpOn || flag_PurgeOn)
        {
            if ((millis() - PumpStartMs) >= PumpRunMs)
            {
                PumpStop();
            }
            else
            {
                ledcWrite(Channel2, 250);
                ledcWrite(Channel3, 0);
            }
        }
        else
        {
            ledcWrite(Channel2, 0);
            ledcWrite(Channel3, 0);

            if (stirrer_check == 1)
            {
                speed_stirrer = 0;
                StirrerOff();
                stirrer_check = 0;
            }
        }

        
      }
    }
  }
  else
  {
    static bool checkinit = 0;
    if (checkinit == 0)
    {
      pinMode(47, INPUT_PULLDOWN);
      pinMode(45, INPUT_PULLDOWN);
      pinMode(46, INPUT_PULLDOWN);
      pinMode(48, INPUT_PULLDOWN);
      checkinit = 1;
      Wire1.end();
    }
    // vTaskDelay(100);
  }
}





int initial_read = 0;
void ntc_read(uint8_t pinno1)
{
  static float previous_mag_temp = 0;
  static float previous_coil_temp = 0;
  static float previous_oil_temp = 0;
  static float previous_amb_temp = 0;
  float X, Vout, TempC, AMB_A, AMB_CAL; // Vout in A0
  Vout = analogRead(pinno1);
  X = ((Vout / 4095.0) * 3.3);
  float voltage = X * ADC_CORRECTION;
  float Rt = (voltage * R1) / (VCC - voltage);
  float invT = (1.0 / T_REF) + (1.0 / BETA) * log(Rt / R0);
  float tempK = 1.0 / invT; // Temperature in Kelvin
  // AMB_A = tempK - 273.15; // Convert to Celsius
  AMB_A = (20.381 * pow(X, 6)) - (150.1 * pow(X, 5)) + (421.18 * pow(X, 4)) - (552.69 * pow(X, 3)) + (319.19 * pow(X, 2)) - (4.209 * X);
  AMB_CAL = (-2e-07 * pow(AMB_A, 6)) + (7e-05 * pow(AMB_A, 5)) - (0.0133 * pow(AMB_A, 4)) + (1.2832 * pow(AMB_A, 3)) - (69.352 * pow(AMB_A, 2)) + (1896.6 * AMB_A) - 23498;
  // TempC = ((0.813 * (X * X * X * X * X * X)) + (0.0883 * (X * X * X * X * X)) - (33.56 * (X * X * X * X)) + (141.49 * (X * X * X)) - (240.13 * (X * X)) + ((227.31) * X) + 18.903);
  // TempC = ((13.736 *(X*X*X*X)) - (93.262 *(X*X*X)) + (238.84 *(X*X)) + ((224.25) * X) + 163.02)/10;
  // TempC = ((14.122 * (X * X * X * X * X)) - (111.42 * (X * X * X * X)) + (327.9 * (X * X * X)) - (438.19 * (X * X)) + (297.95 * X) - 31.058); // y = 14.122x5 - 111.42x4 + 327.9x3 - 438.19x2 + 297.95x - 31.058
  // TempC = X ;
  // TempC =((20.419*(X*X*X*X*X)) - (158.44*(X*X*X*X)) + (449.17*(X*X*X)) - (563.28*(X*X)) + (341.66*X) - 33.457);//20.419x5 - 158.44x4 + 449.17x3 - 563.28x2 + 341.66x - 33.457
  // AMB_A = X;
  // AMB_A = ((8431.5 * (X * X * X)) - (3814.9 * (X * X)) + (813.44 * (X)) - 43.41); // 8431.5x3 - 3814.9x2 + 813.44x - 43.41
  // AMB_CAL= -6.0 * pow(10, -14) * pow(AMB_A, 6) +
  //       1.0 * pow(10, -10) * pow(AMB_A, 5) -
  //       8.0 * pow(10, -8) * pow(AMB_A, 4) +
  //       2.0 * pow(10, -5) * pow(AMB_A, 3) -
  //       0.0008 * pow(AMB_A, 2) -
  //       0.0492 * AMB_A +
  //       30.938;
  // Debug::println(TempC);
  // Debug::print(pinno1);
  // Debug::print(" Pin Voltage :");
  // Debug::println(Vout);
  if (flag_FryInMode)
  {
    // removed by shubham to update the temperature in fry mode without limit switch conditions
    // static uint8_t update_data=0;
    // if (Check_Limit() == 0)
    // {
    //   static uint32_t timer = 0;
    //   if (millis() - timer >= 950 && update_data <= 30)
    //   {
    //     update_data++;
    //     timer = millis();
    //   }
    //   if (update_data >= 30) // 45
    //   {
    if (pinno1 == MAG_ADC_TEMP)
    {
      static uint8_t count2 = 0;
      float moving_average2 = (AMB_CAL + (previous_amb_temp * count2)) / (count2 + 1);
      if (count2 < 10)
      {
        count2++;
      }
      mag_temp = moving_average2;
      previous_amb_temp = mag_temp;
    }
    else if (pinno1 == ntc_magnetron)
    {
      static uint8_t count = 0;
      float moving_average = (TempC + (previous_oil_temp * count)) / (count + 1);
      oil_temp = moving_average;
      previous_oil_temp = oil_temp;
      if (count < 100)
      {
        count++;
      }
      static uint8_t count1 = 0;
      static float previous_oil_temp1 = 0;
      float moving_average1 = (TempC + (previous_oil_temp1 * count1)) / (count1 + 1);

      previous_oil_temp1 = moving_average1;
      if (count1 < 10)
      {
        count1++;
      }
#ifdef FRYING_DEVICE

      if (Threshold_temp_fry_Check && (oil_temp < (Threshold_temp_fry - 45)))
      {
        Threshold_temp_fry = Threshold_temp_fry + (5);
        Threshold_temp_fry_Check = false;
      }
#endif

      //  Debug::println(Vout);
      // Debug::println(oil_temp);
    }
    // }
    // // }
    // else
    // {
    //   update_data = 0;
    // }
  }
  else
  {
    if (pinno1 == MAG_ADC_TEMP)
    {
      static uint8_t count2 = 0;
      float moving_average2 = (AMB_A + (previous_amb_temp * count2)) / (count2 + 1);
      if (count2 < 10)
      {
        count2++;
      }
      mag_temp = moving_average2;
      previous_amb_temp = mag_temp;
    }
  }

  return;
}
void handleButtonState(int &currentButtonState, volatile bool *flagButtonDet, volatile bool *flagButtonDetPress,
                       volatile bool *flagButtonLongPress, volatile bool *flagButtonPressed, bool isCookingMode)
{
  switch (currentButtonState)
  {
  case BUTTON_SINGLE_PRESS:
    *flagButtonDet = true;
    if (isCookingMode)
    {
      *flagButtonDet = false;
      idle = 0;
      *flagButtonPressed = true;
    }
    break;

  case BUTTON_DOUBLE_PRESS:
    *flagButtonDetPress = true;
    break;

  case BUTTON_LONG_PRESS:
    *flagButtonLongPress = true;
    break;

  case BUTTON_UNKNOWN:
  default:
    break;
  }
  currentButtonState = BUTTON_UNKNOWN;
}

/*
CheckButInt Function is detecting button is
single press,Double press or Long press
Respective Flag will be set.
*/
void CheckButInt()
{
  if (currentIndButtonState != BUTTON_UNKNOWN)
  {
    switch (currentIndButtonState)
    {
    case BUTTON_SINGLE_PRESS:
      flag_ButIndDet = true;
      if (Log_execution.Cooking_mode == 1)
      {
        flag_ButIndDet = false;
        idle = 0;
        flag_BleButtonPressed = true;
      }
      break;
    case BUTTON_DOUBLE_PRESS:
      flag_ButDoublePressIndDet = true;
      break;
    case BUTTON_LONG_PRESS:
      flag_ButLongPressIndDet = true;
      break;
    }
    currentIndButtonState = BUTTON_UNKNOWN; // Reset state immediately
  }

  if (currentMagButtonState != BUTTON_UNKNOWN)
  {
    switch (currentMagButtonState)
    {
    case BUTTON_SINGLE_PRESS:
      flag_ButMagDet = true;
      if (Log_execution.Cooking_mode == 1)
      {
        flag_ButMagDet = false;
        idle = 0;
        flag_BleButtonPressed = true;
      }
      break;
    case BUTTON_DOUBLE_PRESS:
      flag_ButDoublePressMagDet = true;
      break;
    case BUTTON_LONG_PRESS:
      flag_ButLongPressMagDet = true;
      break;
    }
    currentMagButtonState = BUTTON_UNKNOWN; // Reset state immediately
  }
}
/*
Below is ISR function exceute at every 1 Second
Timer Count decremented and check timer is finished or not.
*/
void ARDUINO_ISR_ATTR hwtimer_isr()
{
  if (flag_FryStartRunning_Mag)
  {
    if (FryStartSecs_Mag > 0)
      FryStartSecs_Mag--;
    else
    {
      flag_FryStartRunning_Mag = 0;
    }
  }
  if (flag_FryStartRunning_Ind)
  {
    if (FryStartSecs_Ind < FRY_MAX_HRS)
      FryStartSecs_Ind++;
    else
      flag_FryStartCompleted = 1;
  }
  if (flag_QuickStartRunning_Mag)
  {
    if (QuickStartSecs_Mag > 0)
    {
      QuickStartSecs_Mag--;
    }
    else
    {
      flag_QuickStartCompleted_Mag = 1;
    }
  }

  if (flag_QuickStartRunning_Ind)
  {
    if (QuickStartSecs_Ind > 0)
    {
      QuickStartSecs_Ind--;
    }
    else
    {
      flag_QuickStartCompleted_Ind = 1;
    }
  }
  // In your loop or timer callback (called every second)
  if (thermalProtection_StartTime)
  {
    if (THERMAL_COOLDOWN_TIME > 0)
    {
      THERMAL_COOLDOWN_TIME--;

      if (THERMAL_COOLDOWN_TIME % 10 == 0)
      {
        ThermalProtectionState state;
        state.isActive = true;
        state.remainingTime = THERMAL_COOLDOWN_TIME;
        Nvs_ThermalProtectionHandler(state, true);
      }
    }
    else
    {
      thermalProtection_StartTime_completed = 1;
    }
  }

  if (flag_RecipeInstructionRunning_Ind)
  {
    if (RecipeInstructionSecs_Ind > 0)
    {
      RecipeInstructionSecs_Ind--;
    }
    else
    {
      flag_RecipeInstructionCompleted_Ind = 1;
    }
  }

  if (flag_RecipeInstructionRunning_Mag)
  {
    if (RecipeInstructionSecs_Mag > 0)
    {
      RecipeInstructionSecs_Mag--;
    }
    else
    {
      flag_RecipeInstructionCompleted_Mag = 1;
    }
  }

  if (flag_RecipeInstruction_idle)
  {
    if (RecipeInstructionSecs_Idle > 0)
      RecipeInstructionSecs_Idle--;
  }

  if (flag_MagOn)
  {
    MagOnSec++;
    if (MagOnSec <= ((uint8_t)(40 * ((double)Mag_Power / 100))) && ontime_counter < maxontime)
    {
      if (digitalRead(MAG_PIN) == LOW)
      {
        MagOn_Tick = millis();
      }
      offtime_counter = 0;
      ontime_counter++;
      digitalWrite(MAG_PIN, HIGH);
#ifdef DUBAI_DEVICE
      if (INDUCTION_STATE && Ind_Power > 40)
      {
        Prev_Ind_Power = Ind_Power;
        Ind_Power = 40;
        IndController_SetPower(Ind_Power);
        // Display_PrintPower(DISP_IND, Ind_Power);
        char data[50] = "";
        sprintf(data, "INDPOWER=%d", Ind_Power);
        BLE_SendData(data);
      }
#endif
    }
    else if (MagOnSec < 40)
    {
      if (Mag_Power != 100)
      {
        ontime_counter = 0;
      }
      digitalWrite(MAG_PIN, LOW);
#ifdef DUBAI_DEVICE
      if (INDUCTION_STATE)
      {
        Ind_Power = Prev_Ind_Power;
        IndController_SetPower(Ind_Power);
        // Display_PrintPower(DISP_IND, Ind_Power);
        char data[50] = "";
        sprintf(data, "INDPOWER=%d", Ind_Power);
        BLE_SendData(data);
      }
#endif
    }
    else
    {
      MagOnSec = 0;
    }
    if (ontime_counter >= maxontime)
    {
      offtime_counter++;
      digitalWrite(MAG_PIN, LOW);
#ifdef DUBAI_DEVICE
      if (INDUCTION_STATE)
      {
        Ind_Power = Prev_Ind_Power;
        IndController_SetPower(Ind_Power);
        // Display_PrintPower(DISP_IND, Ind_Power);
        char data[50] = "";
        sprintf(data, "INDPOWER=%d", Ind_Power);
        BLE_SendData(data);
      }
#endif
    }
    if (offtime_counter >= maxofftime)
    {
      MagOnSec = 0;
      ontime_counter = 0;
      digitalWrite(MAG_PIN, HIGH);
#ifdef DUBAI_DEVICE
      if (INDUCTION_STATE && Ind_Power > 40)
      {
        Prev_Ind_Power = Ind_Power;
        Ind_Power = 40;
        IndController_SetPower(Ind_Power);
        // Display_PrintPower(DISP_IND, Ind_Power);
        char data[50] = "";
        sprintf(data, "INDPOWER=%d", Ind_Power);
        BLE_SendData(data);
      }
#endif
    }
  }
  else
  {
    MagOnSec = 0;
  }

  if (flag_StirrerOn && Check_LimitandPogoPins() == 0 && ((flag_RecipeInstructionRunning_Mag || flag_RecipeInstructionRunning_Ind) || (flag_QuickStartRunning_Mag || flag_QuickStartRunning_Ind || fry_stirrer_run)))
  {
    dispstirrer = 1;
    if (StirrerRunSecs_Tick < 4 && Stirrer_fwdrun >= 1)
    {
      if (fwd == 0)
      {
        stir_fwd = 1;
        fwd = 1;
      }
      StirrerRunSecs_Tick++;
      Stirrer_fwdrun--;
      if (Stirrer_fwdrun == 0)
      {
        StirrerRunSecs_Tick = 4;
      }
    }
    else if (StirrerRunSecs_Tick < 5)
    {
      stir_pause = 1;
      StirrerRunSecs_Tick++;
    }
    else if (StirrerRunSecs_Tick < 7 && Stirrer_backrun >= 1)
    {
      Stirrer_backrun--;
      if (fwd == 1)
      {
        stir_rev = 1;
        fwd = 0;
      }
    }
    else if (StirrerRunSecs_Tick < 7 && Stirrer_backrun == 0)
    {
      stir_pause = 1;
      StirrerRunSecs_Tick = 0;
    }
    else
    {
      StirrerRunSecs_Tick = 0;
    }
  }
  else
  {
    if (dispstirrer == 1)
    {
      StirrerRunSecs_Tick = 0;
      stir_stop = 1;
      dispstirrer = 0;
    }
  }

}
/*
below function is defined isr rountine for every 1sec
*/
void Init_HWTimer()
{
  // Use 1st timer of 4 (counted from zero).
  // Set 80 divider for prescaler (see ESP32 Technical Reference Manual for more
  // info).
  hwtimer = timerBegin(0, 80, true);

  // Attach onTimer function to our timer.
  timerAttachInterrupt(hwtimer, &hwtimer_isr, true);

  // Set alarm to call onTimer function every second (value in microseconds).
  // Repeat the alarm (third parameter)
  timerAlarmWrite(hwtimer, 1000000, true);

  // Start an alarm
  timerAlarmEnable(hwtimer);
}
/*
Display_Update_Task() is change menu up and down
according to encoder rotation and value
*/
void Display_Update_Task()
{
  // Update Menu On Induction Display
  if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
  {
    // Movement Dir
    if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
    {
      DispMenu_Ind.up();
    }
    else
    {
      DispMenu_Ind.down();
    }
    LastEncVal_Ind = Read_EncoderVal(ENC_IND);
  }

  if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
  {
    // Movement Dir
    if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
    {
      DispMenu_Mag.up();
    }
    else
    {
      DispMenu_Mag.down();
    }

    LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
  }
}

/*
Display_ind function to print menu in induction
display for very first time on device boot only
*/
void display_ind(SimpleMenu *_menu)
{
  if (flag_DispUpdateDisable_Ind == 0)
  {
    uint8_t menu_index = DispMenu_Ind.menuLocation;
    String line1 = _menu->name; // Menu name
    drawMultiLineString(DISP_IND, nullptr, nullptr, line1.c_str());
    Display_PrintTimeMin(DISP_IND, menu_settings[menu_index].ind_time);
    Display_PrintPower(DISP_IND, menu_settings[menu_index].ind_power);
  }
}

/*
Display_mag function to print menu in microwave
display for very first time on device boot only
*/
void display_mag(SimpleMenu *_menu)
{
  if (flag_DispUpdateDisable_Mag == 0)
  {
    uint8_t menu_index = DispMenu_Mag.menuLocation;
    String line1 = _menu->name; // Menu name
    drawMultiLineString(DISP_MAG, nullptr, nullptr, line1.c_str());
    Display_PrintTimeMin(DISP_MAG, menu_settings[menu_index].mag_time);
    Display_PrintPower(DISP_MAG, menu_settings[menu_index].mag_power);
  }
}

void displayValue_(SimpleMenu *_menu)
{
}

void IRAM_ATTR isr_button_ind()
{
  flag_IntButDet_Ind = 1;
}

void IRAM_ATTR isr_button_mag()
{
  flag_IntButDet_Mag = 1;
}

/*
Idle function of induction and select function
to execute different mode Ex: start Food
*/
void SM_Func_Ind_Idle()
{
  if (flag_RecipeInMode == 0 && flag_FryInMode == 0)
  {
    if (statMachine_Ind.executeOnce)
    {
      DispMenu_Ind.menuLocation = 0;
      SimpleMenu *cur = DispMenu_Ind.next(0);
      if (cur != NULL)
      {
        Display_PrintMenu(DISP_IND, cur->name);
        Display_PrintTimeMin(DISP_IND, 240);
        Display_PrintPower(DISP_IND, 100);
        if (flag_QuickStartRunning_Mag)
        {
          Display_stirrer(1);
          Display_stirrer_mag(1);
        }
        else
        {
          Display_stirrer(0);
          Display_stirrer_mag(0);
        }
        Display_pump(0);
        Display_purge(0);
      }
    }
    if (flag_ButIndDet)
    {
      flag_ButIndDet = 0;
      Debug::println("flag_ButIndDet Detected");
      DispMenu_Ind.select();
    }

    //  Update Menu On Induction Display
    if (flag_DispUpdateDisable_Ind == 0)
    {
      if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
      {
        // Movement Dir
        if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
        {
          DispMenu_Ind.up();
        }
        // Neg Dir
        else
        {
          DispMenu_Ind.down();
        }
        LastEncVal_Ind = Read_EncoderVal(ENC_IND);
      }
    }
    flag_BleButtonPressed = 0;
  }
}

/*
Idle function of Magnetron and select function
to execute different mode Ex: start Food
*/
void SM_Func_Mag_Idle()
{

  if (flag_RecipeInMode == 0 && flag_FryInMode == 0)
  {
    if (statMachine_Mag.executeOnce)
    {
      DispMenu_Mag.menuLocation = 0;
      SimpleMenu *cur = DispMenu_Mag.next(0);
      if (cur != NULL)
      {
        Display_PrintMenu(DISP_MAG, cur->name);
        Display_PrintTimeMin(DISP_MAG, 240);
        Display_PrintPower(DISP_MAG, 100);
        if (Check_LimitandPogoPins() == 0 && flag_QuickStartRunning_Ind)
        {
          Display_stirrer_mag(1);
          Display_stirrer(1);
        }
        else
        {
          Display_stirrer_mag(0);
        }
        Display_pump_mag(0);
        Display_purge_mag(0);
      }
    }
    //   if (statMachine_Ind.currentState == sm_ind_idle->index) {
    //   Display_stirrer(0);
    //   Display_pump(0);
    //       Display_purge(0);
    // }

    if (flag_ButMagDet)
    {
      flag_ButMagDet = 0;
      Debug::println("flag_ButMagDet Detected");
      DispMenu_Mag.select();
    }
    if (flag_DispUpdateDisable_Mag == 0)
    {
      if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
      {

        if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
        {
          Debug::printf("idle\r\n");
          DispMenu_Mag.up();
        }
        else
        {
          Debug::printf("idle2\r\n");
          DispMenu_Mag.down();
        }

        LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
      }
    }
  }
}

/*
below function default the intial flag and
trasist the  induction run function
*/
void SM_Func_Ind_PreQuickStart()
{
  warm_time = 1;
  wait_time = 1;
  quick_pan_detect = 0;
  recoverythershold = 0;
  Log_execution.quick_run_ind = 1;
  statMachine_Ind.transitionTo(sm_ind_quickstartrun);
  return;
}

/*
below function default the intial flag and
trasist the Magnetron run function
*/
void SM_Func_Mag_PreQuickStart()
{

  // Added to skip prequick start and directly jump into QuickStart Run
  warm_time = 1;
  wait_time = 1;
  quick_pan_detect = 0;
  MaxMagOn_time = maxontime;
  MaxMagoff_time = maxofftime;
  Log_execution.quick_run_mag = 1;
  statMachine_Mag.transitionTo(sm_mag_quickstartrun);
  return;
}
/*
Below is Quickstart induction run Function
this function update timer on screen and check error
by double click it enter in stirrer pump display segmant
using flag flag_StirrerPumpScreenActive is set.
and by single enter in power selection
*/
void SM_Func_Ind_QuickStartRun()
{
  static bool flag_StirrerPumpScreenActive = 0, flagstirrer = 0, flagThesoldTemp = 0, flagBackScreen = 0;
  static bool flag_Purgeind = 0;
  static uint8_t index_StirrerPumpScreen = 0;
  static uint8_t stirrer_speed_index = 0; // 0=Low, 1=Med, 2=High, 3=VHigh, 4=Off
  static int8_t stirrer_enc = 0;          // 0=Low, 1=Med, 2=High, 3=VHigh, 4=Off
  static int8_t power_count = 0;
  static uint32_t quickstart_1sec_tick_ms = 0;
  static uint32_t stirrer_on_timer = 0, pump_on_timer = 0, purge_on_timer = 0;
  static bool flag_LowVoltageReduced = 0;
  static uint16_t Ind_Power_BeforeReduce = 0;
  static uint8_t low_voltage_zone = 0;

  if (flag_StirrerPumpScreenActive && QuickStartSecs_Ind == 0)
  {
    flag_StirrerPumpScreenActive = 0;
    flag_QuickStartCompleted_Ind = 1;
  }

  // ----------------------------------------------------
  // Background 1-second QuickStart task
  // Runs even when Stirrer/Pump/Purge screen is active.
  // Handles:
  // - UpdateLog()
  // - snapshot_ind_secs++
  // - Ble_livelog()
  // - 40-sec induction power drop to 40%
  // - Pan type detection
  // ----------------------------------------------------
  if (flag_QuickStartRunning_Ind)
  {
    if (millis() - quickstart_1sec_tick_ms >= 1000)
    {
      quickstart_1sec_tick_ms = millis();

      on2cook_para.cooking_mode = MODE_MANUAL;

      UpdateLog(0, flag_QuickStartRunning_Ind, flag_QuickStartRunning_Mag);

      snapshot_ind_secs++;

      Ble_livelog();

      if (power_count == 40)
      {
        power_count = 41;

        // 40-sec logic is an intentional QuickStart power change.
        // If voltage cap is active, update the restore target also.
        // Otherwise voltage recovery may wrongly restore old 100/80 later.
        if (flag_LowVoltageReduced)
        {
          if (Ind_Power_BeforeReduce > 40)
            Ind_Power_BeforeReduce = 40;
        }

        if (Ind_Power > 40)
        {
          Ind_Power = 40;
          IndController_SetPower(Ind_Power);

          char data[50] = "";
          sprintf(data, "INDPOWER=%d", Ind_Power);
          BLE_SendData(data);

          Debug::println("40 sec completed: Induction power capped to 40");
        }

        quick_pan_detect = 1;
      }
      else if (power_count < 40)
      {
        power_count++;

        if (power_count == 40)
        {
          strcpy(Pan_type, Indcontroller_IndCurr() > 130 ? "SS" : "AL");
        }
      }
    }
  }
  else
  {
    quickstart_1sec_tick_ms = millis();
  }

  if (flag_StirrerPumpScreenActive)
  {
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);

    if (QuickStartSecs_Ind == 0)
    {
      flag_QuickStartCompleted_Ind = 1;
    }

    // Handle button press for menu selection
    if (flag_ButIndDet && !flagstirrer && !flagThesoldTemp)
    {
      flag_ButIndDet = 0;

      switch (index_StirrerPumpScreen)
      {
      case 0: // Stirrer
        flagstirrer = 1;

        // Visual indication only: user is on Stirrer screen.
        // This does not mean motor is actually running.
        Display_stirrer(1);
        Display_stirrer_mag(1);

        Display_pump(0);
        Display_purge(0);
        Display_purge_mag(0);

        Display_PrintMenu(DISP_IND, "stirrer");

        stirrer_enc = flag_Stirrerind ? stirrer_speed_index : 0;

        switch (stirrer_enc)
        {
        case 0:
          Display_PrintMenu(DISP_IND, "Low");
          break;

        case 1:
          Display_PrintMenu(DISP_IND, "Med");
          break;

        case 2:
          Display_PrintMenu(DISP_IND, "High");
          break;

        case 3:
          Display_PrintMenu(DISP_IND, "Very High");
          break;

        case 4:
          Display_PrintMenu(DISP_IND, "OFF");
          break;
        }

        Debug::println("Stirrer Mode Select");
        break;

      case 1: // Pump - direct fixed 5 sec run
      {
        Debug::println("Starting Pump for 5 seconds");

        PumpStartDeciSecs(10.0f, PUMP_MODE_NORMAL); 

        flag_Pumpind = 1;

        Display_stirrer(0);
        Display_stirrer_mag(0);
        Display_purge(0);
        Display_purge_mag(0);

        Display_pump(1);
        Display_pump_mag(1);
        Display_PrintMenu(DISP_IND, "PUMP");

        Debug::println("Pump fixed run = 1 sec");

        break;
      }

      case 2: // Purge - direct fixed 45 sec run
        flag_Purgeind = 1;

        PumpStartDeciSecs(50, PUMP_MODE_PURGE); 

        Display_stirrer(0);
        Display_stirrer_mag(0);
        Display_pump(0);
        Display_pump_mag(0);

        Display_PrintMenu(DISP_IND, "Purge");
        Display_purge(1);
        Display_purge_mag(1);

        Debug::println("Purge fixed run = 5 sec");

        break;

      case 3: // Threshold
        flagThesoldTemp = 1;

        Display_stirrer(0);
        Display_stirrer_mag(0);
        Display_pump(0);
        Display_pump_mag(0);
        Display_purge(0);
        Display_purge_mag(0);

        Display_PrintMenu(DISP_IND, String(Threshold_temp));
        break;

      case 4: // Back
        flagBackScreen = 1;
        flag_StirrerPumpScreenActive = 0;

        // Back to actual status-based icon, not visual menu indicator.
        Display_stirrer(flag_Stirrerind ? 1 : 0);
        Display_stirrer_mag(flag_Stirrerind ? 1 : 0);

        Display_pump(0);
        Display_pump_mag(0);
        Display_purge(0);
        Display_purge_mag(0);

        Display_PrintMenu(DISP_IND, "Start");
        break;
      }
    }

    // Handle stirrer mode confirmation
    else if (flag_ButIndDet && flagstirrer)
    {
      flag_ButIndDet = 0;
      flagstirrer = 0;

      stirrer_speed_index = stirrer_enc;

      if (stirrer_enc == 4) // Off
      {
        flag_StirrerOn = 0;
        flag_Stirrerind = 0;
        speed_stirrer = 0;

        StirrerOff();

        strcpy(stir_mode, "OFF");
        BLE_SendData("STIRRER=OFF");

        Debug::println("Stirrer Off");
      }
      else
      {
        if (flag_StirrerOn)
        {
          StirrerOff();
          flag_StirrerOn = 0;
          delay(10);
        }

        switch (stirrer_enc)
        {
        case 0: // Low
          speed_stirrer = Low;
          strcpy(stir_mode, "LOW");
          BLE_SendData("STIRRER=ON,LOW");
          break;

        case 1: // Med
          speed_stirrer = Med;
          strcpy(stir_mode, "MED");
          BLE_SendData("STIRRER=ON,MED");
          break;

        case 2: // High
          speed_stirrer = High;
          strcpy(stir_mode, "HIGH");
          BLE_SendData("STIRRER=ON,HIGH");
          break;

        case 3: // VHigh
          speed_stirrer = Vhigh;
          strcpy(stir_mode, "VHIGH");
          BLE_SendData("STIRRER=ON,VHIGH");
          break;
        }

        Stirrer_fwdrun = random(1, 4);
        StirrerOn();

        flag_Stirrerind = 1;
        flag_StirrerOn = 1;
        stir_off = 1;

        Debug::printf("speed=%d \n", speed_stirrer);
      }

      // Keep visual icon because user is still on Stirrer screen.
      Display_stirrer(1);
      Display_stirrer_mag(1);

      Display_PrintMenu(DISP_IND, stir_mode);

      stirrer_enc = 0;
    }

    // Handle threshold temperature confirmation
    else if (flag_ButIndDet && flagThesoldTemp)
    {
      flag_ButIndDet = 0;
      flagThesoldTemp = 0;

      Display_PrintMenu(DISP_IND, String(Threshold_temp));
      Debug::printf("temp=%d \n", Threshold_temp);
    }

    // Handle back screen exit
    else if (flag_ButIndDet && flagBackScreen)
    {
      flag_ButIndDet = 0;
      flagBackScreen = 0;
      flag_StirrerPumpScreenActive = 0;

      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintMenu(DISP_IND, "Start");

      // Back to actual status-based icon, not visual menu indicator.
      Display_stirrer(flag_Stirrerind ? 1 : 0);
      Display_stirrer_mag(flag_Stirrerind ? 1 : 0);
    }

    // Handle double or long press to exit stirrer pump screen
    if (flag_ButDoublePressIndDet || flag_ButLongPressIndDet)
    {
      flag_ButDoublePressIndDet = 0;
      flag_ButLongPressIndDet = 0;

      flag_StirrerPumpScreenActive = 0;
      flagstirrer = 0;
      flagThesoldTemp = 0;
      flagBackScreen = 0;

      Display_PrintMenu(DISP_IND, "Start");

      // Back to actual status-based icon, not visual menu indicator.
      Display_stirrer(flag_Stirrerind ? 1 : 0);
      Display_stirrer_mag(flag_Stirrerind ? 1 : 0);

      Display_pump(0);
      Display_pump_mag(0);
      Display_purge(0);
      Display_purge_mag(0);
    }

    // Handle encoder changes
    if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
    {
      int16_t enc_diff = Read_EncoderVal(ENC_IND) - LastEncVal_Ind;

      if (!flagstirrer && !flagThesoldTemp)
      {
        // Menu navigation
        if (enc_diff > 0)
          index_StirrerPumpScreen = (index_StirrerPumpScreen < 4) ? index_StirrerPumpScreen + 1 : 4;
        else
          index_StirrerPumpScreen = (index_StirrerPumpScreen > 0) ? index_StirrerPumpScreen - 1 : 0;

        switch (index_StirrerPumpScreen)
        {
        case 0:
          // Visual indication only: user is highlighting Stirrer.
          Display_stirrer(1);
          Display_stirrer_mag(1);

          Display_pump(0);
          Display_pump_mag(0);
          Display_purge(0);
          Display_purge_mag(0);

          Display_PrintMenu(DISP_IND, flag_Stirrerind ? stir_mode : "STIRRER");
          break;

        case 1:
          Display_stirrer(0);
          Display_stirrer_mag(0);

          Display_pump(1);
          Display_pump_mag(1);

          Display_purge(0);
          Display_purge_mag(0);

          Display_PrintMenu(DISP_IND, "PUMP");
          break;

        case 2:
          Display_stirrer(0);
          Display_stirrer_mag(0);

          Display_pump(0);
          Display_pump_mag(0);

          Display_purge(1);
          Display_purge_mag(1);

          Display_PrintMenu(DISP_IND, "PURGE");
          break;

        case 3:
          Display_stirrer(0);
          Display_stirrer_mag(0);
          Display_pump(0);
          Display_pump_mag(0);
          Display_purge(0);
          Display_purge_mag(0);

          Display_PrintMenu(DISP_IND, "THRESHOLD");
          break;

        case 4:
          Display_stirrer(0);
          Display_stirrer_mag(0);
          Display_pump(0);
          Display_pump_mag(0);
          Display_purge(0);
          Display_purge_mag(0);

          Display_PrintMenu(DISP_IND, "BACK");
          break;
        }
      }
      else if (flagstirrer)
      {
        // Stirrer mode selection
        if (enc_diff > 0)
          stirrer_enc = (stirrer_enc < 4) ? stirrer_enc + 1 : 0;
        else
          stirrer_enc = (stirrer_enc > 0) ? stirrer_enc - 1 : 4;

        // Keep stirrer icon visible while selecting speed.
        Display_stirrer(1);
        Display_stirrer_mag(1);

        switch (stirrer_enc)
        {
        case 0:
          Display_PrintMenu(DISP_IND, "Low");
          break;

        case 1:
          Display_PrintMenu(DISP_IND, "Med");
          break;

        case 2:
          Display_PrintMenu(DISP_IND, "High");
          break;

        case 3:
          Display_PrintMenu(DISP_IND, "VHigh");
          break;

        case 4:
          Display_PrintMenu(DISP_IND, "OFF");
          break;
        }
      }
      else if (flagThesoldTemp)
      {
        Threshold_temp = max(0, Threshold_temp + (enc_diff > 0 ? 10 : -10));
        Display_PrintMenu(DISP_IND, String(Threshold_temp));
      }

      LastEncVal_Ind = Read_EncoderVal(ENC_IND);
    }
  }
  else // Quick start main logic
  {
    // Temperature threshold handling
    if (!recoverythershold && oil_temp > Threshold_temp && quick_pan_detect == 1)
    {
      IndController_PowerOn(0);
      recoverythershold = 1;
      Debug::println("Threshold reached");
    }
    else if (recoverythershold && oil_temp < (Threshold_temp - 10))
    {
      recoverythershold = 0;
      IndController_PowerOn(1);
      Debug::println("Recovery Threshold reached");
    }

    // Enter stirrer pump screen on double press
    if (flag_ButDoublePressIndDet)
    {
      flag_ButDoublePressIndDet = 0;

      flag_StirrerPumpScreenActive = 1;
      index_StirrerPumpScreen = 0;

      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintMenu(DISP_IND, flag_Stirrerind ? stir_mode : "STIRRER");

      // Visual indication only on entry to Stirrer screen.
      Display_stirrer(1);
      Display_stirrer_mag(1);

      Display_pump(0);
      Display_pump_mag(0);
      Display_purge(0);
      Display_purge_mag(0);
    }

    // Induction error and pan detection
    static bool flag_PauseIndError = 0;

    if (flag_QuickStartRunning_Ind)
    {
      static bool err_flag = 0;
      char e[30] = "";

      if (Check_LimitandPogoPins() == 0)
      {
        if (stir_on == 0 && flag_StirrerOn == 1)
        {
          Display_stirrer(1);
          Display_stirrer_mag(1);

          dispstirrer = 1;
          stir_fwd = 1;
          speed_stirrer = Med;
          Stirrer_fwdrun = random(2, 4);

          strcpy(stir_mode, "MED");
          BLE_SendData("STIRRER=ON,MED");

          StirrerOn();

          flag_Stirrerind = 1;
          stir_on = 1;
        }
      }
      else
      {
        Display_stirrer(0);
        Display_stirrer_mag(0);
      }

      if (IndController_CheckNoPan() == 1)
      {
        BLE_SendData("IND=PAUSE");

        sprintf(e, "No Pan");
        UpdateLog(0, 0, 0, e);
        Display_PrintError(DISP_IND, e);

        flag_PauseIndError = 1;
        flag_QuickStartRunning_Ind = 0;

        AudioController_PlayFile_Name("I Paused");
        Display_stirrer(flag_Stirrerind ? 1 : 0);
      }
      else if (IndController_ReadError() != 0 && IndController_ReadError() != 10)
      {
        uint8_t error = IndController_ReadError();

        if (flag_PauseIndError == 0)
        {
          BLE_SendData("IND=PAUSE");

          char data1[50] = "";

          switch (error)
          {
          case 2:
            sprintf(e, "Circuit failure");
            break;

          case 3:
            sprintf(e, "IGBT over temperature");
            break;

          case 4:
            sprintf(e, "IGBT Sensor Failure");
            break;

          case 5:
            sprintf(e, "Oversurface overheated");
            break;

          case 6:
            sprintf(e, "surface sensor failure");
            break;

          case 7:
            sprintf(e, "overcurrent");
            break;

          case 8:
            sprintf(e, "overvoltage");
            break;

          case 9:
            sprintf(e, "undervoltage");
            break;

          case 10:
            sprintf(e, "communication failed");
            break;
          }

          Display_PrintError(DISP_IND, e);
          Debug::printf("Induction Error %d\r\n", error);

          sprintf(data1, "Error=%s", e);
          BLE_SendData(data1);

          IndController_PowerOn(0);
          AudioController_PlayFile_Name("I Paused");

          flag_PauseIndError = 1;
          flag_QuickStartRunning_Ind = 0;

          struct timeval tv;
          gettimeofday(&tv, NULL);

          if ((tv.tv_sec - time_sec) < 120 && err_no == error && errgen == 1)
          {
            errcount++;
          }
          else
          {
            errcount = 1;
          }

          err_flag = 0;
          Display_stirrer(0);
        }

        // Log error every second while error persists
        static uint32_t last_error_log_time = 0;

        if (millis() - last_error_log_time >= 1000)
        {
          last_error_log_time = millis();
          UpdateLog(0, 0, 0, e);
        }
      }
      else if (err_flag == 0)
      {
        Nvs_Errcountupdate(0, 1, 0);
        err_flag = 1;
      }
    }
    else
    {
      static uint16_t audio_play = 0, err_cnt = 0;

      if (flag_PauseIndError)
      {
        if (IndController_ReadError() == 0 && IndController_CheckNoPan() == 0)
        {
          audio_play = 0;
          err_cnt = 0;

          char data[50] = "";
          sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
          BLE_SendData(data);

          Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
          Display_PrintMenu(DISP_IND, "Start");

          if (Ind_Power != 0)
            IndController_PowerOn(1);

          AudioController_PlayFile_Name("I Start");

          flag_PauseIndError = 0;
          flag_QuickStartRunning_Ind = 1;
        }
        else
        {
          uint8_t err = IndController_ReadError();

          if (errcount <= 4)
          {
            if (audio_play == 0 || audio_play == 500 || audio_play == 700)
            {
              char err_audio[20] = "";
              sprintf(err_audio, "E%d", err);

              if (audio_play <= 500)
                AudioController_PlayFile_Name(err_audio);

              if (audio_play >= 700 && err_cnt >= 5)
              {
                AudioController_PlayFile_Name("restart");
                audio_play = 0;
                err_cnt = 5;
              }

              err_cnt++;

              if (err_cnt < 5)
                audio_play = 0;

              Nvs_Errcountupdate(err, errcount, 1);
            }

            audio_play++;
          }
          else
          {
            if (err_cnt == 0)
              Display_PrintMenu(DISP_IND, "Contact to Support");

            if (audio_play == 0 || audio_play == 500 || audio_play == 700)
            {
              char err_audio[20] = "";
              sprintf(err_audio, "E%d", err);

              if (audio_play <= 500)
                AudioController_PlayFile_Name(err_audio);

              if (audio_play >= 700 && err_cnt >= 5)
              {
                AudioController_PlayFile_Name("contact");
                audio_play = 0;
                err_cnt = 5;
              }

              if (err_cnt < 5)
                audio_play = 0;

              err_cnt++;
              Nvs_Errcountupdate(err, errcount, 1);
            }

            audio_play++;
          }
        }
      }
    }

    // Handle button and BLE commands
    if (flag_ButIndDet || flag_BleIndPause || flag_BleIndStart)
    {
      if (flag_ButIndDet)
      {
        flag_ButIndDet = 0;
        flag_QuickStartInd_PowerOrTime = !flag_QuickStartInd_PowerOrTime;
      }

      if (flag_BleIndPause)
      {
        IndController_PowerOn(0);
        flag_BleIndPause = 0;
        flag_QuickStartRunning_Ind = 0;

        BLE_SendData("IND=PAUSE");
        AudioController_PlayFile_Name("I Paused");

        Display_PrintMenu(DISP_IND, "Pause");
        Display_stirrer(flag_Stirrerind ? 1 : 0);
      }

      if (flag_BleIndStart)
      {
        AudioController_PlayFile_Name("I Start");

        IndController_PowerOn(1);

        flag_BleIndStart = 0;
        flag_QuickStartRunning_Ind = 1;

        char data[50] = "";
        sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
        BLE_SendData(data);

        Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
        Display_PrintMenu(DISP_IND, "Start");
        Display_stirrer(flag_Stirrerind ? 1 : 0);
      }

      if (flag_QuickStartInd_PowerOrTime == 0)
      {
        Display_SelectDisplay(DISP_IND);
        Display_PrintPower(DISP_IND, Ind_Power);
        Display_PrintMenu(DISP_IND, "Power");

        char powerbuf[10] = "";
        sprintf(powerbuf, " %d", Ind_Power);
        drawpowerString(powerbuf, 2);

        Display_stirrer(flag_Stirrerind ? 1 : 0);
      }
      else
      {
        Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
        Display_PrintMenu(DISP_IND, "Start");
        Display_stirrer(1);
        Display_stirrer_mag(1);
      }
    }

#ifdef VOLTAGE_CHECK

    // HIGH VOLTAGE HARD STOP
    if (flag_QuickStartRunning_Ind && on2cook_para.Induction_voltage > 255)
    {
      UpdateLog(0, 0, 0, "voltage high");
      Debug::println("Pan removed or Induction Voltage exceeded limit. Stopping.");

      Display_PrintError(DISP_MAG, "Voltage High");
      Display_PrintError(DISP_IND, "Voltage High");

      BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");

      Mag_Off();
      IndController_PowerOn(0);

      QuickStartSecs_Ind = 0;
      AudioController_PlayFile_Name("Voltage");

      flag_QuickStartRunning_Ind = 0;
      flag_voltageerror = 1;

      flag_LowVoltageReduced = 0;
      Ind_Power_BeforeReduce = 0;
      low_voltage_zone = 0;
    }

    // // ZONE 1: 202-212V -> maximum allowed power = 80
    // else if (flag_QuickStartRunning_Ind &&
    //          on2cook_para.Induction_voltage <= 212 &&
    //          on2cook_para.Induction_voltage > 202)
    // {
    //   if (!flag_LowVoltageReduced)
    //   {
    //     // Save intended power before voltage cap.
    //     Ind_Power_BeforeReduce = Ind_Power;

    //     flag_LowVoltageReduced = 1;
    //     low_voltage_zone = 1;

    //     Debug::println("Low voltage 202-212V: voltage cap active, max 80");
    //     UpdateLog(0, 0, 0, "voltage low 202-212 - max cap 80");
    //   }

    //   low_voltage_zone = 1;

    //   uint16_t capped_power = Ind_Power_BeforeReduce;

    //   if (capped_power > 80)
    //     capped_power = 80;

    //   // Apply only if actual power is different.
    //   // This allows 70 -> 80 when voltage improves from Zone 2 to Zone 1,
    //   // but does not allow 40 -> 80 if restore target was updated to 40.
    //   if (Ind_Power != capped_power)
    //   {
    //     Ind_Power = capped_power;
    //     IndController_SetPower(Ind_Power);

    //     char data[50];
    //     sprintf(data, "INDPOWER=%d", Ind_Power);
    //     BLE_SendData(data);

    //     Display_PrintPower(DISP_IND, Ind_Power);

    //     Debug::printf("Voltage Zone 1: power set to capped value %d\n", Ind_Power);
    //   }
    // }

    // // ZONE 2: 180-202V -> maximum allowed power = 70
    // else if (flag_QuickStartRunning_Ind &&
    //          on2cook_para.Induction_voltage <= 202 &&
    //          on2cook_para.Induction_voltage >= 180)
    // {
    //   if (!flag_LowVoltageReduced)
    //   {
    //     // Save intended power before voltage cap.
    //     Ind_Power_BeforeReduce = Ind_Power;

    //     flag_LowVoltageReduced = 1;
    //     low_voltage_zone = 2;

    //     Debug::println("Low voltage 180-202V: voltage cap active, max 70");
    //     UpdateLog(0, 0, 0, "voltage low 180-202 - max cap 70");
    //   }

    //   low_voltage_zone = 2;

    //   uint16_t capped_power = Ind_Power_BeforeReduce;

    //   if (capped_power > 70)
    //     capped_power = 70;

    //   if (Ind_Power != capped_power)
    //   {
    //     Ind_Power = capped_power;
    //     IndController_SetPower(Ind_Power);

    //     char data[50];
    //     sprintf(data, "INDPOWER=%d", Ind_Power);
    //     BLE_SendData(data);

    //     Display_PrintPower(DISP_IND, Ind_Power);

    //     Debug::printf("Voltage Zone 2: power set to capped value %d\n", Ind_Power);
    //   }
    // }

    // // VOLTAGE RESTORED ABOVE 225V
    // // Restore intended power before voltage cap.
    // else if (flag_QuickStartRunning_Ind &&
    //          flag_LowVoltageReduced &&
    //          on2cook_para.Induction_voltage > 225)
    // {
    //   flag_LowVoltageReduced = 0;
    //   low_voltage_zone = 0;

    //   Ind_Power = Ind_Power_BeforeReduce;
    //   Ind_Power_BeforeReduce = 0;

    //   IndController_SetPower(Ind_Power);

    //   char powerbuf[10] = "";
    //   sprintf(powerbuf, " %d", Ind_Power);
    //   drawpowerString(powerbuf, 2);

    //   char data[50];
    //   sprintf(data, "INDPOWER=%d", Ind_Power);
    //   BLE_SendData(data);

    //   Display_PrintPower(DISP_IND, Ind_Power);

    //   Debug::printf("Voltage restored: power restored to intended value %d\n", Ind_Power);
    //   UpdateLog(0, 0, 0, "voltage restored - power restored");
    // }

    // // HARD STOP for critically low voltage below 180V
    // if (flag_QuickStartRunning_Ind &&
    //     on2cook_para.Induction_voltage < 180 &&
    //     on2cook_para.Induction_voltage > 10)
    // {
    //   UpdateLog(0, 0, 0, "voltage critically low");
    //   Debug::println("Induction Voltage critically low. Stopping.");

    //   Display_PrintError(DISP_MAG, "Voltage Low");
    //   Display_PrintError(DISP_IND, "Voltage Low");

    //   BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");

    //   Mag_Off();
    //   IndController_PowerOn(0);

    //   QuickStartSecs_Ind = 0;
    //   flag_QuickStartRunning_Ind = 0;

    //   AudioController_PlayFile_Name("Voltage");

    //   flag_voltageerror = 1;

    //   flag_LowVoltageReduced = 0;
    //   Ind_Power_BeforeReduce = 0;
    //   low_voltage_zone = 0;
    // }

#endif

    // Handle stop conditions
    if (flag_QuickStartCompleted_Ind || flag_ButLongPressIndDet || flag_BleQuickStart_Stop_Ind || (flag_ButLongPressIndDet && flag_voltageerror))
    {
      Log_execution.quick_run_ind = 0;
      power_count = 0;
      Ind_Power = 0;

      memset(Pan_type, 0, sizeof(Pan_type));

      on2cook_para.cooking_mode = MODE_IDLE;

      UpdateRuntimeSummary(snapshot_ind_secs, snapshot_mag_secs);
      snapshot_ind_secs = 0;

      flag_ButLongPressIndDet = 0;
      flag_BleQuickStart_Stop_Ind = 0;

      QuickStartSecs_Ind = 0;

      Display_PrintTimeMin(DISP_IND, 240);

      BLE_SendData("INDQUICKSTART=STOP");
      AudioController_PlayFile_Name("I Stopped");

      flag_QuickStartCompleted_Ind = 0;
      flag_QuickStartRunning_Ind = 0;
      flag_DispUpdateDisable_Ind = 0;

      flag_LowVoltageReduced = 0;
      Ind_Power_BeforeReduce = 0;
      low_voltage_zone = 0;

      SimpleMenu *cur = DispMenu_Ind.next(0);

      if (cur != NULL)
      {
        Display_PrintMenu(DISP_IND, cur->name);
      }

      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintPower(DISP_IND, Ind_Power);

      char data[50] = "";

      sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
      BLE_SendData(data);

      sprintf(data, "INDPOWER=%d", Ind_Power);
      BLE_SendData(data);

      if (!flag_QuickStartRunning_Mag)
      {
        if (flag_StirrerOn && flag_Stirrerind == 1)
        {
          flag_Stirrerind = 0;

          StirrerOff();

          Display_stirrer(0);
          Display_stirrer_mag(0);

          BLE_SendData("STIRRER=OFF");
        }
      }

      if (flag_PumpOn || flag_PurgeOn)
      {
        PumpStop();
      }

      IndController_SetPower(Ind_Power);
      IndController_PowerOn(0);

      Ble_livelog();

      statMachine_Ind.transitionTo(sm_ind_idle);
    }

    // Display timer update only.
    // Log and 40-sec power cap are handled at the top of this function.
    if (flag_QuickStartRunning_Ind && flag_QuickStartInd_PowerOrTime == 1)
    {
      static uint16_t Last_QuickStartSecs_Ind = 0;

      if (Last_QuickStartSecs_Ind != QuickStartSecs_Ind)
      {
        Last_QuickStartSecs_Ind = QuickStartSecs_Ind;
        Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      }
    }

    // Handle encoder for timer or power
    int16_t currentEncVal = Read_EncoderVal(ENC_IND);

    if (LastEncVal_Ind != currentEncVal)
    {
      int16_t encoderDiff = abs(LastEncVal_Ind - currentEncVal);
      uint16_t adjustmentValue = encoderDiff * 10;

      if (LastEncVal_Ind > currentEncVal)
      {
        if (flag_QuickStartInd_PowerOrTime == 1)
        {
          Display_SelectDisplay(DISP_IND);
          drawpowerString("", 2);

          QuickStartSecs_Ind = (QuickStartSecs_Ind > adjustmentValue) ? (QuickStartSecs_Ind - adjustmentValue) : 0;

          Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
          Display_PrintMenu(DISP_IND, "Start");
        }
        else
        {
          Ind_Power = (Ind_Power > adjustmentValue) ? (Ind_Power - adjustmentValue) : 0;

          Display_PrintPower(DISP_IND, Ind_Power);
          Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);

          IndController_SetPower(Ind_Power);

          char powerbuf[10] = "";
          sprintf(powerbuf, " %d", Ind_Power);
          drawpowerString(powerbuf, 2);

          char data[50];
          sprintf(data, "INDPOWER=%d", Ind_Power);
          BLE_SendData(data);
        }
      }
      else
      {
        if (flag_QuickStartInd_PowerOrTime == 1)
        {
          Display_SelectDisplay(DISP_IND);
          drawpowerString("", 2);

          QuickStartSecs_Ind = (QuickStartSecs_Ind + adjustmentValue <= 1200) ? (QuickStartSecs_Ind + adjustmentValue) : 1200;

          Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
          Display_PrintMenu(DISP_IND, "Start");
        }
        else
        {
          Ind_Power = (Ind_Power + adjustmentValue <= 100) ? (Ind_Power + adjustmentValue) : 100;

          Display_PrintPower(DISP_IND, Ind_Power);

          char powerbuf[10] = "";
          sprintf(powerbuf, " %d", Ind_Power);
          drawpowerString(powerbuf, 2);

          IndController_SetPower(Ind_Power);

          char data[50];
          sprintf(data, "INDPOWER=%d", Ind_Power);
          BLE_SendData(data);
        }
      }

      LastEncVal_Ind = currentEncVal;
    }

    if (flag_BleProcessTimeChanged_Ind)
    {
      flag_BleProcessTimeChanged_Ind = 0;

      if (flag_QuickStartRunning_Ind == 1)
      {
        QuickStartSecs_Ind += BleProcessTimeValue_Ind;

        char data[50] = "";
        sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
        BLE_SendData(data);

        Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
        Display_PrintMenu(DISP_IND, "Start");
      }
      else
      {
        Ind_Power = BleProcessTimeValue_Ind;

        char data[50] = "";
        sprintf(data, "INDPOWER=%d", Ind_Power);
        BLE_SendData(data);

        IndController_SetPower(Ind_Power);
        Display_PrintPower(DISP_IND, Ind_Power);
      }
    }
  }
}
/*Below is Quickstart Microwave run Function
this function update timer on screen and check error
by double click it enter in stirrer pump display segmant
using flag flag_StirrerPumpScreenActive is set.
and by single enter in power selection
*/
void SM_Func_Mag_QuickStartRun()
{
  static bool flag_StirrerPumpScreenActive = 0, flagstirrer = 0, flagThesoldTemp = 0, flag_Stirrermag = 0, flag_Pumpmag = 0, audio_playseq = 0, flagBackScreen = 0;
  static uint8_t index_StirrerPumpScreen = 0, stirrer_speed_index = 0;
  static int8_t stirrer_enc = 0, ply_cnt = 0;
  static uint16_t count = 0;

  static uint8_t current_error_code = 0;
  static uint32_t last_error_log_time = 0;
  static const uint32_t ERROR_LOG_INTERVAL = 1000; // Log every 1 second

  // Helper function to get error message - defined once, used everywhere
  auto getErrorMessage = [](uint8_t p, uint8_t no_pan, char *e)
  {
    if (p == MagError_LEFT_ADJ)
    {
      sprintf(e, "Align Left");
    }
    else if (p == MagError_RIGHT_ADJ)
    {
      sprintf(e, "Align Right");
    }
    else if (p == MagError_CENTER_ADJ)
    {
      sprintf(e, "Align Center");
    }
    else if (p == MagError_ALIGNMENT)
    {
      sprintf(e, "Align Pan");
    }
    else if (p == MagError_LID_OPEN)
    {
      sprintf(e, "Lid Open");
    }
    else if (p == MagError_NOPAN)
    {
      sprintf(e, "Place pan properly");
    }
    else if (no_pan == 1)
    {
      sprintf(e, "Place Pan Properly");
    }
  };

  if (flag_StirrerPumpScreenActive && QuickStartSecs_Mag == 0)
  {
    flag_StirrerPumpScreenActive = 0;
    flag_QuickStartCompleted_Mag = 0;
  }

  if (flag_StirrerPumpScreenActive) // Stirrer pump threshold value selection screen
  {
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag); // Show default 4 minutes

    if (QuickStartSecs_Mag == 0)
    {
      flag_QuickStartCompleted_Mag = 0;
    }

    if (flag_ButMagDet && !flagstirrer && !flagThesoldTemp) // Stirrer, pump, purge, threshold selected
    {
      flag_ButMagDet = 0;

      switch (index_StirrerPumpScreen)
      {
      case 0: // Stirrer
        flagstirrer = 1;

        // Visual indication only: user is on Stirrer screen.
        // This does NOT mean the stirrer motor is actually running.
        Display_stirrer_mag(1);
        Display_stirrer(1);

        Display_pump_mag(0);
        Display_purge_mag(0);
        Display_purge(0);

        if (flag_Stirrermag)
        {
          // Set stirrer_enc based on current speed
          switch (stirrer_speed_index)
          {
          case 0:
            stirrer_enc = 1;
            Display_PrintMenu(DISP_MAG, "Low");
            break;

          case 1:
            stirrer_enc = 2;
            Display_PrintMenu(DISP_MAG, "Med");
            break;

          case 2:
            stirrer_enc = 3;
            Display_PrintMenu(DISP_MAG, "High");
            break;

          case 3:
            stirrer_enc = 4;
            Display_PrintMenu(DISP_MAG, "Very High");
            break;

          default:
            stirrer_enc = 1;
            Display_PrintMenu(DISP_MAG, "Low");
            break;
          }
        }
        else
        {
          stirrer_enc = 1; // Start with Low if stirrer is off
          Display_PrintMenu(DISP_MAG, "Low");
        }

        Debug::println("Stirrer Mode Select");
        break;

      case 1: // Pump - direct fixed 5 sec run
      {
        Debug::println("Pump Started for 5 seconds");

        PumpStartDeciSecs(10.0f, PUMP_MODE_NORMAL); // 50 deciseconds = 5 seconds

        flag_Pumpmag = 1;

        Display_stirrer_mag(0);
        Display_stirrer(0);

        Display_pump_mag(1);

        Display_purge_mag(0);
        Display_purge(0);

        Display_PrintMenu(DISP_MAG, "PUMP");

        Debug::println("Pump fixed run = 5 sec");
        break;
      }

      case 2: // Purge - direct fixed 45 sec run
      {
        Debug::println("Purge Started for 45 seconds");

        PumpStartDeciSecs(50, PUMP_MODE_PURGE); // 450 deciseconds = 45 seconds

        Display_stirrer_mag(0);
        Display_stirrer(0);

        Display_pump_mag(0);

        Display_purge(1);
        Display_purge_mag(1);

        Display_PrintMenu(DISP_MAG, "PURGE");

        Debug::println("Purge fixed run = 45 sec");
        break;
      }

      case 3: // Threshold
        flagThesoldTemp = 1;

        Display_stirrer_mag(0);
        Display_stirrer(0);

        Display_pump_mag(0);
        Display_purge_mag(0);
        Display_purge(0);

        Display_PrintMenu(DISP_MAG, String(Threshold_temp));
        break;

      case 4: // Back
        flagBackScreen = 1;
        flag_StirrerPumpScreenActive = 0;

        // Back to actual state-based icon, not visual menu indicator
        Display_stirrer_mag(flag_Stirrermag ? 1 : 0);

        Display_pump_mag(0);
        Display_purge_mag(0);
        Display_purge(0);

        Display_PrintMenu(DISP_MAG, "Start");
        break;
      }
    }

    else if (flag_ButMagDet && flagstirrer) // After selecting mode from Stirrer screen
    {
      flag_ButMagDet = 0;
      flagstirrer = 0;

      if (stirrer_enc == 0) // Stirrer will off
      {
        flag_StirrerOn = 0;
        flag_Stirrermag = 0;
        speed_stirrer = 0;

        StirrerOff();

        strcpy(stir_mode, "OFF");
        BLE_SendData("STIRRER=OFF");

        Debug::println("Stirrer Off");
      }
      else
      {
        if (flag_StirrerOn)
        {
          StirrerOff();
          flag_StirrerOn = 0;
          delay(10);
        }

        if (stirrer_enc == 1) // Stirrer will run in Low mode
        {
          speed_stirrer = Low;
          strcpy(stir_mode, "LOW");
          BLE_SendData("STIRRER=ON,LOW");
          stirrer_speed_index = 0;
        }
        else if (stirrer_enc == 2) // Stirrer will run in Medium mode
        {
          speed_stirrer = Med;
          strcpy(stir_mode, "MED");
          BLE_SendData("STIRRER=ON,MED");
          stirrer_speed_index = 1;
        }
        else if (stirrer_enc == 3) // Stirrer will run in High mode
        {
          speed_stirrer = High;
          strcpy(stir_mode, "HIGH");
          BLE_SendData("STIRRER=ON,HIGH");
          stirrer_speed_index = 2;
        }
        else if (stirrer_enc == 4) // Stirrer will run in Very High mode
        {
          speed_stirrer = Vhigh;
          strcpy(stir_mode, "VERY_HIGH");
          BLE_SendData("STIRRER=ON,VERY_HIGH");
          stirrer_speed_index = 3;
        }

        Stirrer_fwdrun = random(1, 4);
        StirrerOn();

        flag_Stirrermag = 1;
        flag_StirrerOn = 1;

        Debug::printf("speed=%d \n", speed_stirrer);
      }

      // Keep icon visible because user is still on Stirrer screen.
      // This is visual indication only.
      Display_stirrer_mag(1);
      Display_stirrer(1);

      Display_PrintMenu(DISP_MAG, stir_mode);

      stirrer_enc = 0;
    }

    else if (flag_ButMagDet && flagThesoldTemp) // Threshold setting value
    {
      flag_ButMagDet = 0;
      flagThesoldTemp = 0;

      Display_PrintMenu(DISP_MAG, String(Threshold_temp));
      Debug::printf("temp=%d \n", Threshold_temp);
    }

    else if (flag_ButMagDet && flagBackScreen)
    {
      flag_ButMagDet = 0;
      flag_StirrerPumpScreenActive = 0;
      flagBackScreen = 0;

      Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
      Display_PrintMenu(DISP_MAG, "Start");

      Display_stirrer_mag(flag_Stirrermag ? 1 : 0);
    }

    if (flag_ButDoublePressMagDet || flag_ButLongPressMagDet) // Exit to timer screen on double or long press
    {
      flag_ButDoublePressMagDet = 0;
      flag_ButLongPressMagDet = 0;

      flag_StirrerPumpScreenActive = 0;
      flagstirrer = 0;
      flagThesoldTemp = 0;
      flagBackScreen = 0;

      Display_PrintMenu(DISP_MAG, "Start");

      // Back to actual state-based icon
      Display_stirrer_mag(flag_Stirrermag ? 1 : 0);

      Display_pump_mag(0);
      Display_purge_mag(0);
      Display_purge(0);
    }

    // Handle encoder changes
    if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
    {
      if (!flagstirrer && !flagThesoldTemp) // Selection menu change
      {
        if (LastEncVal_Mag < Read_EncoderVal(ENC_MAG))
        {
          index_StirrerPumpScreen = (index_StirrerPumpScreen < 4) ? index_StirrerPumpScreen + 1 : 4;
        }
        else
        {
          index_StirrerPumpScreen = (index_StirrerPumpScreen > 0) ? index_StirrerPumpScreen - 1 : 0;
        }

        switch (index_StirrerPumpScreen)
        {
        case 0: // Stirrer
          // Visual indication only: user is highlighting Stirrer.
          Display_stirrer_mag(1);
          Display_stirrer(1);

          Display_pump_mag(0);
          Display_purge_mag(0);
          Display_purge(0);

          Display_PrintMenu(DISP_MAG, flag_Stirrermag ? stir_mode : "STIRRER");
          break;

        case 1: // Pump
          Display_stirrer_mag(0);
          Display_stirrer(0);

          Display_pump_mag(1);

          Display_purge_mag(0);
          Display_purge(0);

          Display_PrintMenu(DISP_MAG, "PUMP");
          break;

        case 2: // Purge
          Display_stirrer_mag(0);
          Display_stirrer(0);

          Display_pump_mag(0);

          Display_purge_mag(1);
          Display_purge(1);

          Display_PrintMenu(DISP_MAG, "PURGE");
          break;

        case 3: // Threshold
          Display_stirrer_mag(0);
          Display_stirrer(0);

          Display_pump_mag(0);
          Display_purge_mag(0);
          Display_purge(0);

          Display_PrintMenu(DISP_MAG, "THRESHOLD");
          break;

        case 4: // Back
          Display_stirrer_mag(0);
          Display_stirrer(0);

          Display_pump_mag(0);
          Display_purge_mag(0);
          Display_purge(0);

          Display_PrintMenu(DISP_MAG, "BACK");
          break;
        }
      }

      else if (flagstirrer) // Stirrer mode selection
      {
        if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
        {
          stirrer_enc = (stirrer_enc < 4) ? stirrer_enc + 1 : 0; // Loop from Very High to Off
        }
        else
        {
          stirrer_enc = (stirrer_enc > 0) ? stirrer_enc - 1 : 4; // Loop from Off to Very High
        }

        // Keep visual icon while selecting stirrer speed
        Display_stirrer_mag(1);
        Display_stirrer(1);

        switch (stirrer_enc)
        {
        case 0:
          Display_PrintMenu(DISP_MAG, "OFF");
          break;

        case 1:
          Display_PrintMenu(DISP_MAG, "Low");
          break;

        case 2:
          Display_PrintMenu(DISP_MAG, "Med");
          break;

        case 3:
          Display_PrintMenu(DISP_MAG, "High");
          break;

        case 4:
          Display_PrintMenu(DISP_MAG, "Very High");
          break;
        }
      }

      else if (flagThesoldTemp) // Threshold setting value
      {
        if (LastEncVal_Mag < Read_EncoderVal(ENC_MAG))
        {
          Threshold_temp += 10;
        }
        else if (Threshold_temp > 0)
        {
          Threshold_temp -= 10;
        }

        Display_PrintMenu(DISP_MAG, String(Threshold_temp));
      }

      LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
    }
  }

  else // Quick start checking Magnetron error, update timer and log
  {
    if (flag_ButDoublePressMagDet) // Enter stirrer pump selection screen
    {
      flag_ButDoublePressMagDet = 0;
      flag_StirrerPumpScreenActive = 1;
      index_StirrerPumpScreen = 0;

      Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
      Display_PrintMenu(DISP_MAG, flag_Stirrermag ? stir_mode : "STIRRER");

      // Visual indication only: user is on Stirrer screen.
      Display_stirrer_mag(1);
      Display_stirrer(1);

      Display_pump_mag(0);
      Display_purge_mag(0);
      Display_purge(0);
    }

    // Bypass Limits
    static bool flag_PauseMagPogoPins = 0;

    if (flag_QuickStartRunning_Mag)
    {
      if (Check_LimitandPogoPins() == 0)
      {
        if (stir_on == 0 && flag_StirrerOn == 1)
        {
          Display_stirrer(1);
          Display_stirrer_mag(1);

          dispstirrer = 1;
          stir_fwd = 1;
          speed_stirrer = Med;
          Stirrer_fwdrun = random(2, 4);

          strcpy(stir_mode, "MED");
          BLE_SendData("STIRRER=ON,MED");

          StirrerOn();

          flag_Stirrermag = 1;
          stir_on = 1;
        }
      }

      if (Check_LimitandPogoPins() != 0 || IndController_CheckNoPan() != 0) // Check pogo pins or pan placing error
      {
        uint8_t p = Check_LimitandPogoPins();
        uint8_t no_pan = IndController_CheckNoPan();

        // Determine current error code (prioritize pogo pins errors over no pan)
        uint8_t detected_error = (p != 0) ? p : (no_pan == 1 ? 255 : 0); // 255 = special code for no pan

        char e[25] = "";

        // Get error message using helper function
        getErrorMessage(p, no_pan, e);

        // Check if error changed or if 1 second has passed
        bool error_changed = (current_error_code != detected_error);
        bool time_to_log = (millis() - last_error_log_time >= ERROR_LOG_INTERVAL);

        if (detected_error != 0)
        {
          // First time this error occurred or different error
          if (error_changed)
          {
            char data[20] = "MAG=PAUSE";
            BLE_SendData(data);

            Display_PrintError(DISP_MAG, e);

            Mag_Off();
            AudioController_PlayFile_Name("M Paused");

            Display_stirrer(0);
            Display_stirrer_mag(0);

            flag_PauseMagPogoPins = 1;
            flag_QuickStartRunning_Mag = 0;
            count = 0;

            // Log immediately on error change
            UpdateLog(0, 0, 0, e);

            current_error_code = detected_error;
            last_error_log_time = millis();
          }

          // Same error persisting - log every second
          else if (time_to_log)
          {
            UpdateLog(0, 0, 0, e);
            last_error_log_time = millis();
          }
        }

        else if (p == 0 && no_pan == 0 && Check_LimitandPogoPins() == 0 && flag_StirrerPumpScreenActive == 0)
        {
          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
          Display_PrintMenu(DISP_MAG, "Start");

          Display_stirrer(1);
          Display_stirrer_mag(1);

          current_error_code = 0; // Clear error code when resolved
        }
      }
    }

    else
    {
      if (flag_PauseMagPogoPins) // Check if error is resolved
      {
        if (Check_LimitandPogoPins() == 0 && IndController_CheckNoPan() == 0)
        {
          // Error resolved - resume operation
          char data[50] = "";
          sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
          BLE_SendData(data);

          magon_first = 0;
          audio_playseq = 0;

          Display_PrintMenu(DISP_MAG, "Start");
          Display_stirrer(1);
          Display_stirrer_mag(1);
          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);

          flag_PauseMagPogoPins = 0;
          flag_QuickStartRunning_Mag = 1;
          count = 0;

          current_error_code = 0; // Clear error code
          last_error_log_time = 0;
        }
        else
        {
          uint8_t p = Check_LimitandPogoPins();
          uint8_t no_pan = IndController_CheckNoPan();

          // Determine current error code
          uint8_t detected_error = (p != 0) ? p : (no_pan == 1 ? 255 : 0);

          char e[25] = "";

          // Get error message using helper function
          getErrorMessage(p, no_pan, e);

          // Check if error changed or if 1 second has passed
          bool error_changed = (current_error_code != detected_error);
          bool time_to_log = (millis() - last_error_log_time >= ERROR_LOG_INTERVAL);

          if (detected_error != 0)
          {
            // Error changed - update display and send BLE, log immediately
            if (error_changed)
            {
              char data[20] = "MAG=PAUSE";
              BLE_SendData(data);

              Display_PrintError(DISP_MAG, e);

              UpdateLog(0, 0, 0, e);

              current_error_code = detected_error;
              last_error_log_time = millis();
            }

            // Same error persisting - log every second
            else if (time_to_log)
            {
              UpdateLog(0, 0, 0, e);
              last_error_log_time = millis();
            }
          }

          else if (p == 0 && no_pan == 0 && Check_LimitandPogoPins() == 0)
          {
            Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
            Display_PrintMenu(DISP_MAG, "Start");

            Display_stirrer(1);
            Display_stirrer_mag(1);

            current_error_code = 0;
          }
        }

        if (count == 2000)
        {
          count = 0;
          AudioController_PlayFile_Name("check_food");
        }

        count++;
      }

      else if (Check_LimitandPogoPins() == 0 && IndController_CheckNoPan() == 0) // If no error, reset display
      {
        flag_PauseMagPogoPins = 0;
        Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
        // Display_PrintMenu(DISP_MAG, "Start");
      }
    }

    // Handle button and BLE commands
    if (flag_ButMagDet || flag_BleMagPause || flag_BleMagStart)
    {
      if (flag_ButMagDet)
      {
        flag_ButMagDet = 0;
        flag_QuickStartRunning_Mag = !flag_QuickStartRunning_Mag;
      }

      if (flag_BleMagPause)
      {
        flag_BleMagPause = 0;
        flag_QuickStartRunning_Mag = 0;
        BLE_SendData("MAG=PAUSE");
      }

      if (flag_BleMagStart)
      {
        flag_BleMagStart = 0;
        flag_QuickStartRunning_Mag = 1;

        char data[50] = "";
        sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
        BLE_SendData(data);
      }

      if (!flag_QuickStartRunning_Mag)
      {
        char data[20] = "MAG=PAUSE";
        BLE_SendData(data);

        Display_PrintMenu(DISP_MAG, "Pause");

        Mag_Off();
        AudioController_PlayFile_Name("M Paused");
      }
      else
      {
        char data[50] = "";
        sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
        BLE_SendData(data);

        magon_first = 0;
        audio_playseq = 0;

        Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
        Display_PrintMenu(DISP_MAG, "Start");
      }
    }

    // Magnetron control
    if (magon_first == 0 && Check_LimitandPogoPins() == 0)
    {

      magon_first = 1;
      audio_playseq = 0;
    }

    if (audio_playseq == 0 && magon_first == 1 && Check_LimitandPogoPins() == 0)
    {
      if (IndController_CheckNoPan() == 0 && flag_voltageerror != 1)
      {
        if (!flag_QuickStartRunning_Ind)
        {
          IndController_PowerOn(0);
        }

        Mag_On();

        ply_cnt++;

        if (ply_cnt > 95)
        {
          audio_playseq = 1;
          AudioController_PlayFile_Name("M Started");
          ply_cnt = 0;
        }
      }
    }

    if (flag_QuickStartRunning_Mag && IndController_CheckNoPan() == 1)
    {
      Display_PrintError(DISP_MAG, "Voltage High");
      BLE_SendData("MAG=PAUSE");

      Mag_Off();

      flag_QuickStartRunning_Mag = 0; // Stop quick start mode
    }

    if (flag_QuickStartRunning_Mag && on2cook_para.Induction_voltage > 255)
    {
      UpdateLog(0, flag_QuickStartRunning_Ind, 0, "volatge error");

      Display_PrintError(DISP_MAG, "Voltage High");
      Display_PrintError(DISP_IND, "Voltage High");

      BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");

      Mag_Off();
      IndController_PowerOn(0);

      flag_QuickStartRunning_Mag = 0; // Stop quick start mode
      QuickStartSecs_Mag = 0;
      flag_voltageerror = 1;

      AudioController_PlayFile_Name("Voltage");
    }

    if (flag_QuickStartRunning_Mag && on2cook_para.Induction_voltage < 180 && on2cook_para.Induction_voltage > 10)
    {
      UpdateLog(0, flag_QuickStartRunning_Ind, 0, "volatge error");

      Display_PrintError(DISP_MAG, "Voltage Low");
      Display_PrintError(DISP_IND, "Voltage Low");

      BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");

      Mag_Off();
      IndController_PowerOn(0);

      flag_QuickStartRunning_Mag = 0; // Stop quick start mode
      QuickStartSecs_Mag = 0;
      flag_voltageerror = 1;

      AudioController_PlayFile_Name("Voltage");
    }

    // Exit to idle
    if (flag_QuickStartCompleted_Mag || flag_ButLongPressMagDet || flag_BleQuickStart_Stop_Mag || (flag_voltageerror && flag_ButLongPressMagDet))
    {
      flag_voltageerror = 0;
      Log_execution.quick_run_mag = 0;

      flag_ButLongPressMagDet = 0;
      flag_BleQuickStart_Stop_Mag = 0;

      QuickStartSecs_Mag = 0;
      on2cook_para.cooking_mode = MODE_IDLE;

      BLE_SendData("MAGQUICKSTART=STOP");

      Mag_Off();

      UpdateRuntimeSummary(snapshot_ind_secs, snapshot_mag_secs);
      snapshot_ind_secs = 0;

      if (flag_Stirrermag == 1)
      {
        flag_Stirrermag = 0;
        Display_stirrer_mag(0);

        Debug::println("Stirrer Stop");

        StirrerOff();
      }

      if (!flag_QuickStartRunning_Ind)
      {
        IndController_PowerOn(0); // Turn off induction power if not running
        Display_stirrer(flag_Stirrermag ? 1 : 0);

        Debug::println("Induction Power Off");
      }

      if (flag_PumpOn || flag_PurgeOn)
      {
        flag_Pumpmag = 0;
        PumpStop();
      }

      flag_QuickStartCompleted_Mag = 0;
      flag_QuickStartRunning_Mag = 0;
      flag_DispUpdateDisable_Mag = 0;

      SimpleMenu *cur = DispMenu_Mag.next(0);

      if (cur != NULL)
      {
        Display_PrintMenu(DISP_MAG, cur->name);
      }

      AudioController_PlayFile_Name("M_Stopped");

      Ble_livelog();

      statMachine_Mag.transitionTo(sm_mag_idle);
    }

    // Update timer data
    if (flag_QuickStartRunning_Mag)
    {
      on2cook_para.cooking_mode = MODE_MANUAL;

      static uint16_t Last_QuickStartSecs_Mag = 0;
      static uint32_t data_upload = 0;

      if (Last_QuickStartSecs_Mag != QuickStartSecs_Mag)
      {
        Last_QuickStartSecs_Mag = QuickStartSecs_Mag;

        if (!flag_MagError_UNDCURR)
        {
          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
        }
        else
        {
          Display_PrintError(DISP_MAG, "Too Hot!");
        }
      }

      if (millis() - data_upload >= 1000 && !flag_QuickStartRunning_Ind)
      {
        on2cook_para.cooking_mode = MODE_MANUAL;
        data_upload = millis();

        UpdateLog(0, flag_QuickStartRunning_Ind, flag_QuickStartRunning_Mag);

        if (flag_QuickStartRunning_Mag)
          snapshot_mag_secs++;

        Ble_livelog();
      }
    }

    // Handle encoder for timer or power
    int16_t currentEncVal = Read_EncoderVal(ENC_MAG);

    if (LastEncVal_Mag != currentEncVal)
    {
      int16_t encoderDiff = abs(LastEncVal_Mag - currentEncVal);
      uint16_t adjustmentValue = encoderDiff * 10;

      if (LastEncVal_Mag > currentEncVal)
      {
        if (flag_QuickStartRunning_Mag)
        {
          Display_SelectDisplay(DISP_MAG);
          drawpowerString("", 2);

          QuickStartSecs_Mag = (QuickStartSecs_Mag > adjustmentValue) ? (QuickStartSecs_Mag - adjustmentValue) : 0;

          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
          Display_PrintMenu(DISP_MAG, "Start");
        }
        else
        {
          Mag_Power = (Mag_Power > adjustmentValue) ? (Mag_Power - adjustmentValue) : 0;

          Display_PrintPower(DISP_MAG, Mag_Power);
          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);

          char powerbuf[10] = "";
          sprintf(powerbuf, " %d", Mag_Power);
          drawpowerString(powerbuf, 2);

          char data[50];
          sprintf(data, "MAGPOWER=%d", Mag_Power);
          BLE_SendData(data);
        }
      }
      else
      {
        if (flag_QuickStartRunning_Mag)
        {
          Display_SelectDisplay(DISP_MAG);
          drawpowerString("", 2);

          QuickStartSecs_Mag = (QuickStartSecs_Mag + adjustmentValue <= 1200) ? (QuickStartSecs_Mag + adjustmentValue) : 1200;

          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
          Display_PrintMenu(DISP_MAG, "Start");
        }
        else
        {
          Mag_Power = (Mag_Power + adjustmentValue <= 100) ? (Mag_Power + adjustmentValue) : 100;

          Display_PrintPower(DISP_MAG, Mag_Power);
          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);

          char powerbuf[10] = "";
          sprintf(powerbuf, " %d", Mag_Power);
          drawpowerString(powerbuf, 2);

          char data[50];
          sprintf(data, "MAGPOWER=%d", Mag_Power);
          BLE_SendData(data);
        }
      }

      LastEncVal_Mag = currentEncVal;
    }

    if (flag_BleProcessTimeChanged_Mag)
    {
      flag_BleProcessTimeChanged_Mag = 0;

      if (flag_QuickStartRunning_Mag)
      {
        QuickStartSecs_Mag += BleProcessTimeValue_Mag;

        char data[50] = "";
        sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
        BLE_SendData(data);

        Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
      }
      else
      {
        Mag_Power = BleProcessTimeValue_Mag;

        char data[50] = "";
        sprintf(data, "MAGPOWER=%d", Mag_Power);
        BLE_SendData(data);

        Display_PrintPower(DISP_MAG, Mag_Power);
      }
    }
  }
}
void SM_Func_QuickFry()
{
  static bool flag_StirrerPumpScreenActive_IND = 0, flagstirrer = 0, flagThesoldTemp = 0, flag_StirrerPumpScreenActive_MAG = 0, flag_Stirrerind = 0;
  static uint8_t index_StirrerPumpScreen = 0, ply_cnt = 0, temp_pwr = 0;
  static int8_t power_count = 0;
  static bool flag_PauseMagPogoPins = 0, fry_Warmtime = 0, mag_pause_power = 0;
  static uint16_t count = 0, warm_count = 0;
  static uint16_t audio_playseq = 0;
  static bool flag_Frypowerortime_mag = 0;
  static int8_t stirrer_enc = 0;
  speed_stirrer = Med;
  BLE_SendData("STIRRER=ON,MED");
  fry_stirrer_run = 1;
  Stirrer_fwdrun = random(1, 4);
  StirrerOn();
  flag_Stirrerind = 1;
  if (flag_StirrerPumpScreenActive_IND || flag_StirrerPumpScreenActive_MAG)
  {
    static uint16_t acount = 0;
    if (flag_StirrerPumpScreenActive_IND)
    {
      if (flag_ButIndDet && flagstirrer == 0 && flagThesoldTemp == 0)
      {
        flag_ButIndDet = 0;
        if (index_StirrerPumpScreen == 0)
        {
          Debug::println("Stirrer Start");
          flagstirrer = 1;
          Display_PrintMenu(DISP_IND, "OFF");
        }
        else if (index_StirrerPumpScreen == 1)
        {
          flagThesoldTemp = 1;
          drawMultiLineString(DISP_IND, "", String(Threshold_temp), "");
        }
      }
      else if (flag_ButIndDet && flagstirrer)
      {
        Display_PrintMenu(DISP_IND, "STIRRER");

        Debug::printf("mode selected=%d \n", stirrer_enc);
        if (stirrer_enc >= -4)
        {
          flag_buttonstirrer = 0;
          if (stirrer_enc == 1 || stirrer_enc == -1)
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = Low;
            strcpy(stir_mode, "LOW");
            BLE_SendData("STIRRER=ON,LOW");
          }
          else if (stirrer_enc == 2 || stirrer_enc == -2)
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = Med;
            strcpy(stir_mode, "MED");
            BLE_SendData("STIRRER=ON,MED");
          }
          else if (stirrer_enc == 3 || stirrer_enc == -3)
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = High;
            strcpy(stir_mode, "HIGH");
            BLE_SendData("STIRRER=ON,HIGH");
          }
          else if (stirrer_enc == 4 || stirrer_enc == -4)
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = Vhigh;
            strcpy(stir_mode, "VERY_HIGH");
            BLE_SendData("STIRRER=ON,VERY_HIGH");
          }
          fry_stirrer_run = 1;
          Debug::printf("speed=%d \n", speed_stirrer);
          Stirrer_fwdrun = random(1, 4);
          StirrerOn();
          flag_Stirrerind = 1;
        }
        if (stirrer_enc == 0) ////stirrer will off
        {
          flag_buttonstirrer = 1;
          flag_StirrerOn = 0;
          Debug::println("off");
          speed_stirrer = 0;
          StirrerOff();
          delay(10);
          StirrerOff();
        }
        flagstirrer = 0;
        flag_ButIndDet = 0;
        stirrer_enc = 0;
      }
      if (flag_ButIndDet && flagThesoldTemp == 1)
      {
        Display_PrintMenu(DISP_IND, "Threshold");
        Debug::printf("threshold=%d\n", Threshold_temp_fry);
        char threshold_str_ble[20] = {0};
        sprintf(threshold_str_ble, "THRESHOLD=%d", Threshold_temp_fry);
        BLE_SendData(threshold_str_ble);
        flagThesoldTemp = 0;
        flag_ButIndDet = 0;
      }
      if (flag_FryStartRunning_Ind)
      {
        flag_FryStartRunning_Ind = 0;
        // if(recoverythershold==0)
        // {
        IndController_PowerOn(0);
        AudioController_PlayFile_Name("I Paused");
        BLE_SendData("FRYQUICKSTART=PAUSE");
        // }
      }
      if (flag_ButDoublePressIndDet || flag_BleButLongPressIndDet || flag_BleQuickStart_Resume_FRY) // on long press or double press enter in timer screen
      {
        // flagpump=0;
        // flagstirrer=0;
        flag_BleQuickStart_Resume_FRY = 0;
        flag_ButDoublePressIndDet = 0;
        flag_ButLongPressIndDet = 0;
        flag_StirrerPumpScreenActive_IND = 0;
        if (recoverythershold == 0)
        {
          IndController_PowerOn(1);
          flag_FryStartRunning_Ind = 1;
          char data[30] = "";
          BLE_SendData("FRYQUICKSTART=START");
        }
        else
        {
          flag_FryStartRunning_Ind = 1;
          char data[30] = "";
          BLE_SendData("FRYQUICKSTART=START");
        }
        AudioController_PlayFile_Name("I Start");
      }
      // if encoder changed
      if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
      {
        if (flagstirrer == 0 && flagThesoldTemp == 0) // selection menu change according encode value
        {
          if (LastEncVal_Ind < Read_EncoderVal(ENC_IND))
          {
            if (index_StirrerPumpScreen < 1)
            {
              index_StirrerPumpScreen++;
            }
          }
          else
          {
            if (index_StirrerPumpScreen > 0)
            {
              index_StirrerPumpScreen--;
            }
          }
          if (index_StirrerPumpScreen == 0)
          { 
            Display_PrintMenu(DISP_IND, "STIRRER");
            Display_pump(0);
            Display_purge(0);
            Display_stirrer(1); // Blink

            Display_stirrer_mag(1); // Dim all icons on Quick Start exit
            Display_pump_mag(0);
            Display_purge_mag(0);
          }
          else if (index_StirrerPumpScreen == 1)
          {
            Display_PrintMenu(DISP_IND, "Threshold");
          }
        }
        if (flagstirrer)
        {
          if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
          {
            if (stirrer_enc < 4)
            {
              stirrer_enc++;
            }
          }
          else
          {
            if (stirrer_enc > -4)
            {
              stirrer_enc--;
            }
          }

          if (stirrer_enc == 0)
          {
            Display_PrintMenu(DISP_IND, "OFF");
            strcpy(stir_mode, "OFF");
          }
          else if (stirrer_enc == 1 || stirrer_enc == -1)
          {
            Display_PrintMenu(DISP_IND, "Low");
          }
          else if (stirrer_enc == 2 || stirrer_enc == -2)
          {
            Display_PrintMenu(DISP_IND, "Med");
          }
          else if (stirrer_enc == 3 || stirrer_enc == -3)
          {
            Display_PrintMenu(DISP_IND, "High");
          }
          else if (stirrer_enc == 4 || stirrer_enc == -4)
          {
            Display_PrintMenu(DISP_IND, "Very High");
          }
        }
        // Movement Dir
        if (flagThesoldTemp) // thershold setting value
        {
          if (LastEncVal_Ind < Read_EncoderVal(ENC_IND))
          {
            if (Threshold_temp_fry < 220)
              Threshold_temp_fry += 10;
          }
          else
          {
            if (Threshold_temp_fry > 80)
              Threshold_temp_fry -= 10;
          }
          drawMultiLineString(DISP_IND, "", String(Threshold_temp), "");
        }
        LastEncVal_Ind = Read_EncoderVal(ENC_IND);
      }
    }
    else
    {
      if (flag_ButMagDet && flagstirrer == 0 && flagThesoldTemp == 0) // stirrer,pump,thershold selected
      {
        // Debug::println("flag_ButIndDet Detected");
        flag_ButMagDet = 0;
        if (index_StirrerPumpScreen == 0) // After clicking on stirrer
        {
          Debug::println("Stirrer Start");
          flagstirrer = 1;
          // Display_PrintMenu(DISP_MAG, "OFF");
          Display_PrintMenu(DISP_MAG, stir_mode);
        }
        else if (index_StirrerPumpScreen == 1) // after clicking threshold
        {
          flagThesoldTemp = 1;
          drawMultiLineString(DISP_MAG, "", String(Threshold_temp), "");
        }
        // flag_StirrerPumpScreenActive = 0;
      }
      else if (flag_ButMagDet && flagstirrer) // after selecting mode from Stirrer screen
      {
        Display_PrintMenu(DISP_MAG, "STIRRER");
        Debug::printf("mode selected=%d \n", stirrer_enc);
        if (stirrer_enc >= -4)
        {
          // StirrerOn();
          flag_buttonstirrer = 0;
          if (stirrer_enc == 1 || stirrer_enc == -1) // stirrer will run in Low mode
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = Low;
            strcpy(stir_mode, "LOW");
            BLE_SendData("STIRRER=ON,LOW");
          }
          else if (stirrer_enc == 2 || stirrer_enc == -2) // stirrer will run in MED mode
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = Med;
            strcpy(stir_mode, "MED");
            BLE_SendData("STIRRER=ON,MED");
          }
          else if (stirrer_enc == 3 || stirrer_enc == -3) // stirrer will run in HIGH mode
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = High;
            strcpy(stir_mode, "HIGH");
            BLE_SendData("STIRRER=ON,HIGH");
          }
          else if (stirrer_enc == 4 || stirrer_enc == -4) ////stirrer will run in Very HIGH mode
          {
            if (flag_StirrerOn == 1)
            {
              StirrerOff();
              flag_StirrerOn = 0;
              delay(10);
            }
            speed_stirrer = Vhigh;
            strcpy(stir_mode, "VERY_HIGH");
            BLE_SendData("STIRRER=ON,VERY_HIGH");
          }
          fry_stirrer_run = 1;
          Debug::printf("speed=%d \n", speed_stirrer);
          Stirrer_fwdrun = random(1, 4);
          StirrerOn();
          flag_Stirrerind = 1;
        }
        if (stirrer_enc == 0) ////stirrer will off
        {
          flag_buttonstirrer = 1;
          flag_StirrerOn = 0;
          Debug::println("off");
          speed_stirrer = 0;
          StirrerOff();
          delay(10);
          StirrerOff();
          BLE_SendData("STIRRER=OFF");
        }
        flagstirrer = 0;
        flag_ButMagDet = 0;
        stirrer_enc = 0;
      }
      if (flag_ButMagDet && flagThesoldTemp == 1)
      {
        Display_PrintMenu(DISP_MAG, "Threshold");
        flagThesoldTemp = 0;
        flag_ButIndDet = 0;
      }
      if (flag_FryStartRunning_Mag)
      {
        flag_FryStartRunning_Mag = 0;
        Mag_Off();
        AudioController_PlayFile_Name("M Paused");
        char data[20] = "MAGFRYSTART=PAUSE";
        BLE_SendData(data);
      }
      if (flag_ButDoublePressMagDet || flag_ButLongPressMagDet) // on long press or double press enter in timer screen
      {
        // flagpump=0;
        // flagstirrer=0;
        flag_ButDoublePressMagDet = 0;
        flag_ButLongPressMagDet = 0;
        flag_StirrerPumpScreenActive_MAG = 0;
        if (magon_first == 1)
        {
          magon_first = 0;
          flag_FryStartRunning_Mag = 1;
        }
        else
          Display_PrintFry(DISP_MAG, " Set time", "Microwave");
      }
      // if encoder changed
      if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
      {
        if (flagstirrer == 0 && flagThesoldTemp == 0) // selection menu change according encode value
        {
          if (LastEncVal_Mag < Read_EncoderVal(ENC_MAG))
          {
            if (index_StirrerPumpScreen < 1)
            {
              index_StirrerPumpScreen++;
            }
          }
          else
          {
            if (index_StirrerPumpScreen > 0)
            {
              index_StirrerPumpScreen--;
            }
          }
          if (index_StirrerPumpScreen == 0)
          {
            Display_PrintMenu(DISP_MAG, "STIRRER");
          }
          else if (index_StirrerPumpScreen == 1)
          {
            Display_PrintMenu(DISP_MAG, "Threshold");
          }
        }
        if (flagstirrer)
        {
          if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
          {
            if (stirrer_enc < 4)
            {
              stirrer_enc++;
            }
          }
          else
          {
            if (stirrer_enc > -4)
            {
              stirrer_enc--;
            }
          }

          if (stirrer_enc == 0)
          {
            Display_PrintMenu(DISP_MAG, "OFF");
            strcpy(stir_mode, "OFF");
          }
          else if (stirrer_enc == 1 || stirrer_enc == -1)
          {
            Display_PrintMenu(DISP_MAG, "Low");
          }
          else if (stirrer_enc == 2 || stirrer_enc == -2)
          {
            Display_PrintMenu(DISP_MAG, "Med");
          }
          else if (stirrer_enc == 3 || stirrer_enc == -3)
          {
            Display_PrintMenu(DISP_MAG, "High");
          }
          else if (stirrer_enc == 4 || stirrer_enc == -4)
          {
            Display_PrintMenu(DISP_MAG, "Very High");
          }
        }
        // Movement Dir
        if (flagThesoldTemp) // thershold setting value
        {
          if (LastEncVal_Mag < Read_EncoderVal(ENC_MAG))
          {
            if (Threshold_temp_fry < 220)
              Threshold_temp_fry += 10;
          }
          else
          {
            if (Threshold_temp_fry > 80)
              Threshold_temp_fry -= 10;
          }
          drawMultiLineString(DISP_MAG, "", String(Threshold_temp), "");
        }
        LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
      }

      //   if(flag_ButMagDet && flagThesoldTemp==0)//after setting thershold temp value
      //   {
      //     Display_PrintMenu(DISP_MAG, String(Threshold_temp_fry));
      //     Debug::printf("temp=%d \n",Threshold_temp_fry);
      //     flagThesoldTemp=1;
      //     flag_ButMagDet=0;
      //   }
      //   if(flag_ButMagDet && flagThesoldTemp==1)
      //   {
      //     Display_PrintMenu(DISP_MAG,"Threshold");
      //     flagThesoldTemp=0;
      //     flag_ButMagDet=0;
      //   }
      //   if(flag_FryStartRunning_Ind)
      //   {
      //    flag_FryStartRunning_Ind=0;
      //     IndController_PowerOn(0);
      //     AudioController_PlayFile_Name("I Paused");
      //   }
      //   if(flag_FryStartRunning_Mag)
      //   {
      //    acount++;
      //     if(acount==100)
      //     {
      //         flag_FryStartRunning_Mag=0;
      //       Mag_Off();
      //       AudioController_PlayFile_Name("M Paused");
      //     acount=0;
      //     }
      //   }
      //   if (flag_ButDoublePressMagDet || flag_ButLongPressMagDet)// on long press or double press enter in timer screen
      //   {
      //     // flagpump=0;
      //     // flagstirrer=0;
      //     flag_ButDoublePressMagDet = 0;
      //     flag_ButLongPressMagDet =0;
      //     flag_StirrerPumpScreenActive_MAG = 0;
      //      IndController_PowerOn(1);
      //     flag_FryStartRunning_Ind=1;
      //     AudioController_PlayFile_Name("induction_beep");
      //     //AudioController_PlayFile_Name("I Start");
      //     if(magon_first==1)
      //     {
      //       magon_first=0;
      //       flag_FryStartRunning_Mag=1;
      //     }
      //   }
      // // if encoder changed
      //   if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
      //   {
      //     // Movement Dir
      //     if(flagThesoldTemp)//thershold setting value
      //     {
      //       if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
      //       {
      //         if(Threshold_temp_fry<230)
      //           Threshold_temp_fry+=10;
      //       }
      //       else
      //       {
      //         if(Threshold_temp_fry>80)
      //           Threshold_temp_fry-=10;
      //       }
      //       Display_PrintMenu(DISP_MAG, String(Threshold_temp_fry));
      //     }
      //   LastEncVal_Mag  = Read_EncoderVal(ENC_MAG);
      //   }
    }
  }
  else // Fry start  checking induction error,update timer and log
  {
    static uint16_t warmtime_count = 0, waitthreshold_time = 0;
    //  static uint8_t count=0;
    // printing for how much time oil temp is greater than threshold

    // if threshold temp it turning off induction
    if ((!recoverythershold) && (oil_temp > Threshold_temp_fry))
    // if ((!recoverythershold) && (oil_temp > Threshold_temp_fry) && Check_Limit() == 0 && waitthreshold_time >= 30)
    {
      Debug::printf("oil_temp=%f %d\n", oil_temp, Indcontroller_IndCurr());
      IndController_PowerOn(0);
      if (flag_FryStartRunning_Mag)
      {
        Mag_Off();
      }
#ifdef FRYING_DEVICE
      if (!Threshold_temp_fry_Check)
      {
        Threshold_temp_fry = Threshold_temp_fry - (5);
        Threshold_temp_fry_Check = true;
      }
#endif
      recoverythershold = 1;
      printf("Threshold reached\n");
    }
    else if ((recoverythershold) && (oil_temp < (Threshold_temp_fry - 5)))
    // else if ((recoverythershold) && (oil_temp < (Threshold_temp_fry - 10)) && Check_Limit() == 0) // recovery threshold hit turn on
    {
      if (flag_FryStartRunning_Mag)
      {
        Mag_On();
      }
      recoverythershold = 0;
      // IndController_SetPower(Ind_Power);
      IndController_PowerOn(1);
      printf("Recovery Threshold reached\n");
    }

    if (oil_temp > Threshold_temp_fry) // checking induction off or not
    {
      static uint32_t mtime = 0;

      if (millis() - mtime > 200)
      {
        if (waitthreshold_time >= 1)
        // if (waitthreshold_time >= 60 && Check_Limit() == 0)
        {
          Debug::printf("oil_temp=%f %d\n", oil_temp, Indcontroller_IndCurr());
          if (Indcontroller_IndCurr() > 20)
          {
            if (flag_FryStartRunning_Mag)
            {
              Mag_Off();
            }
            IndController_PowerOn(0);
            if (recoverythershold == 0)
            {
              recoverythershold = 1;
            }
          }
        }
        // IndController_PowerOn(0);
        //  count++;
        //   if(count==60)
        //   {
        //     count==0;
        //     Debug::printf("oil_temp=%f %d\n",oil_temp, Indcontroller_IndCurr());
        //     if(Indcontroller_IndCurr()>20)
        //     {
        //       IndController_PowerOn(0);
        //       if(recoverythershold==0)
        //       {
        //         recoverythershold=1;
        //       }
        //     }
        //   }
        mtime = millis();
        if (oil_temp > (float)220.0)
        {
          if (flag_FryStartRunning_Mag)
          {
            Mag_Off();
          }
          IndController_PowerOn(0);
          recoverythershold = 0;
          waitthreshold_time = 1;
        }
      }
    }

    // shubham changed this for removing condition where induction power is set to 40 percent when the lid is opened and set to 100 after 30 seconds of lid closes
    // whenever lid is open induction power set to 40
    //  if (Check_Limit() != 0 && flag_FryStartRunning_Ind)
    //  {
    //    static uint32_t timer = 0;
    //    static bool set_power = 0;
    //    if (fry_lid_close == 0)
    //    {
    //      Display_PrintMenu(DISP_MAG, " Close the  Lid");
    //      if (AudioController_IsPlaying() == false)
    //        AudioController_PlayFile_Name("closelid");
    //      // Ind_Power=40;
    //      Backup_Ind_power = Ind_Power;
    // Ind_Power=40;
    //      IndController_SetPower(40);
    //      IndController_PowerOn(1);
    //      BLE_SendData("INDPOWER=40");

    //     fry_lid_close = 1;
    //     waitthreshold_time = 0;
    //   }
    //   if (millis() - timer >= 1000)
    //   {
    //     static int8_t count = 0;
    //     if (warmtime_count < fry_power_saving_time)
    //     {
    //       set_power = 0;
    //       timer = millis();
    //       Debug::printf("warm time count =%d %d\n", warmtime_count, fry_power_saving_time);
    //       warmtime_count++;
    //     }
    //     count++;
    //     if (count >= 30)
    //     {
    //       count = 0;
    //       if (AudioController_IsPlaying() == false)
    //         AudioController_PlayFile_Name("closelid");
    //     }
    //   }
    //   if (warmtime_count >= fry_power_saving_time) // checking if the time is reached or not before entering power-saving mode
    //   {
    //     if (set_power == 0)
    //     {
    //       Debug::printf("power_saving =%d %d\n", warmtime_count, fry_power_saving_time);
    //       Ind_Power = 30;
    //       IndController_SetPower(30);
    //       set_power = 1;
    //       BLE_SendData("INDPOWER=30");
    //     }
    //     //  IndController_PowerOn(1);
    //   }
    // }

    // if (Check_Limit() == 0) // lid is close
    // {
    //   static uint32_t timer = 0;
    //   if (fry_lid_close)
    //   {
    //     Display_PrintFry(DISP_MAG, " Set time", "Microwave");
    //     // Ind_Power=Backup_Ind_power;
    //     Ind_Power = 40;
    //     BLE_SendData("INDPOWER=40");
    //     IndController_SetPower(Ind_Power);
    //     IndController_PowerOn(1);
    //     timer = millis();
    //     warmtime_count = 0;
    //     recoverythershold = 0;
    //     fry_lid_close = 0;
    //   }
    //   if (millis() - timer >= 1000 && waitthreshold_time < 30) // Wait for 60 seconds after the lid closes and then check the thresold
    //   {
    //     // Debug::printf("limit_clse_time=%d \n",waitthreshold_time);
    //     if (flag_FryStartRunning_Mag && FryStartSecs_Mag > 0)
    //     {
    //       Ind_Power = 100;
    //       BLE_SendData("INDPOWER=100");
    //       IndController_SetPower(Ind_Power);
    //     }
    //     timer = millis();
    //     waitthreshold_time++;
    //     if (waitthreshold_time == 30)
    //     {
    //       Ind_Power = 100;
    //       BLE_SendData("INDPOWER=100");
    //       IndController_SetPower(Ind_Power);
    //     }
    //   }
    // }
    // shubham end changes here
    // if((recoverythershold && (oil_temp < (Threshold_temp_fry-10))) && Check_Limit()!=0)// warm time in case of lidopen once threshold hit
    // {
    //   if(fry_Warmtime==0)
    //   {
    //     temp_pwr=Ind_Power;
    //     Ind_Power=40;
    //     IndController_SetPower(40);
    //     IndController_PowerOn(1);
    //     fry_Warmtime=1;
    //   }
    //   if(warm_count==120)
    //   {
    //     Ind_Power=temp_pwr;
    //     // Ind_Power=40;
    //     IndController_SetPower(Ind_Power);
    //     IndController_PowerOn(1);
    //   }
    // }
    // else
    // {
    //   fry_Warmtime=0;
    // }

    if (flag_ButDoublePressIndDet) // enter in threshold config  screen
    {
      flag_ButDoublePressIndDet = 0;
      if (flag_FryStartRunning_Ind)
      {
        flag_StirrerPumpScreenActive_IND = 1;
        index_StirrerPumpScreen = 0;
        Display_PrintMenu(DISP_IND, "STIRRER");
      }
    }

    if (flag_ButDoublePressMagDet) // enter in threshold config
    {
      flag_ButDoublePressMagDet = 0;
      if (flag_FryStartRunning_Ind)
      {
        flag_StirrerPumpScreenActive_MAG = 1;
        index_StirrerPumpScreen = 0;
        Display_PrintMenu(DISP_MAG, "STIRRER");
      }
    }
    // Check Ind Error
    static bool flag_PauseIndError = 0;
    if (flag_FryStartRunning_Ind)
    {
      static bool err_flag = 0;
      char e[30] = "";
      if (IndController_CheckNoPan() == 1) // check pan is plac or not
      {
        BLE_SendData("IND=PAUSE");
        sprintf(e, "No Pan");
        Display_PrintError(DISP_IND, e);
        flag_PauseIndError = 1;
        flag_FryStartRunning_Ind = 0;
      }
      if (IndController_ReadError() != 0 && IndController_ReadError() != 10) // check if any  induction error is ther or not
      {
        BLE_SendData("IND=PAUSE");

        // Skip Pause and Directly Display Error
        uint8_t error = IndController_ReadError();
        char data1[50] = "";
        if (error == 2)
        {
          sprintf(e, "Circuit failure", error);
        }
        else if (error == 3)
        {
          sprintf(e, "IGBT over temperature", error);
        }
        else if (error == 4)
        {
          sprintf(e, "IGBT Sensor Failure", error);
        }
        else if (error == 5)
        {
          sprintf(e, "Oversurface overheated", error);
        }
        else if (error == 6)
        {
          sprintf(e, "surface sensor failure", error);
        }
        else if (error == 7)
        {
          sprintf(e, "overcurrent", error);
        }
        else if (error == 8)
        {
          sprintf(e, "overvoltage", error);
        }
        else if (error == 9)
        {
          sprintf(e, "undervoltage", error);
        }
        else if (error == 10)
        {
          sprintf(e, "communication failed", error);
        }

        Display_PrintError(DISP_IND, e);
        Debug::printf("Induction Error %d\r\n", error);
        //////////////////////////////////////////
        sprintf(data1, "Error=%s", e);
        BLE_SendData(data1);
        IndController_PowerOn(0);
        AudioController_PlayFile_Name("I Paused");
        flag_PauseIndError = 1;
        flag_FryStartRunning_Ind = 0;
        struct timeval tv;
        gettimeofday(&tv, NULL);
        if ((tv.tv_sec - time_sec) < 120 && err_no == error && errgen == 1)
        {
          errcount = errcount + 1;
        }
        else
        {
          errcount = 1;
        }
        err_flag = 0;
      }
      else
      {
        if (err_flag == 0) // update nvs flash resetting error counter
        {
          Display_PrintMenu(DISP_IND, "Start");
          Nvs_Errcountupdate(0, 1, 0);
          err_flag = 1;
        }
      }
    }
    else // checking induction error is still there or not play error audio
    {
      static uint16_t audio_play = 0, err_cnt = 0;
      if (flag_PauseIndError)
      {
        if (IndController_ReadError() == 0 && IndController_CheckNoPan() == 0)
        {
          audio_play = 0;
          err_cnt = 0;
          char data[50] = "";
          sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
          BLE_SendData(data);
          // TODO :Ind Start
          Display_PrintMenu(DISP_IND, "Start"); // Add this to show "Start" on display
          Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
          if (Ind_Power != 0)
            IndController_PowerOn(1);
          // AudioController_PlayFile(68);
          AudioController_PlayFile_Name("I Start");
          flag_PauseIndError = 0;
          flag_FryStartRunning_Ind = 1;
          // Debug::printf("Induction Error Cleared\r\n");
        }
        else
        {
          uint8_t err = IndController_ReadError();
          if (errcount <= 4)
          { // if(err_cnt>=0 && err_cnt<5)
            if (audio_play == 0 || audio_play == 500 || audio_play == 700)
            {
              char err_audio[20] = "";
              sprintf(err_audio, "E%d", err);
              if (audio_play <= 500)
                AudioController_PlayFile_Name(err_audio);
              if (audio_play >= 700 && err_cnt >= 5)
              {
                AudioController_PlayFile_Name("restart");
                audio_play = 0;
                err_cnt = 5;
              }
              // audio_play++;
              // audio_play=0;
              err_cnt++;
              if (err_cnt < 5)
                audio_play = 0;
              Nvs_Errcountupdate(err, errcount, 1);
            }
            audio_play++;
          }
          else
          {
            if (err_cnt == 0)
              Display_PrintMenu(DISP_IND, "Contact to Support");
            if (audio_play == 0 || audio_play == 500 || audio_play == 700)
            {
              char err_audio[20] = "";
              sprintf(err_audio, "E%d", err);
              if (audio_play <= 500)
                AudioController_PlayFile_Name(err_audio);
              if (audio_play >= 700 && err_cnt >= 5)
              {
                AudioController_PlayFile_Name("contact");
                audio_play = 0;
                err_cnt = 5;
              }
              // audio_play++;
              if (err_cnt < 5)
                audio_play = 0;
              err_cnt++;
              Nvs_Errcountupdate(err, errcount, 1);
            }
            audio_play++;
          }
        }
      }
    }

    if (flag_FryStartRunning_Mag)
    {
      if (Check_LimitandPogoPins() != 0) // check pogo pins  or pan placing error
      // if(Check_Limit()!=0)
      {
        char data[20] = "MAG=PAUSE";
        BLE_SendData(data);
        // delay();
        // TODO :Mag Stop
        // uint8_t p = Check_LimitandPogoPins();
        // uint8_t p = Check_Limit();  //Maharshi
        uint8_t p = Check_LimitandPogoPins();
        char e[25] = "";
        if (p == MagError_LEFT_ADJ)
        {
          sprintf(e, "Align Left");
        }
        else if (p == MagError_RIGHT_ADJ)
        {
          sprintf(e, "Align Right");
        }
        else if (p == MagError_CENTER_ADJ)
        {
          sprintf(e, "Align Center");
        }
        else if (p == MagError_ALIGNMENT)
        {
          sprintf(e, "Align Pan");
        }
        else if (p == MagError_LID_OPEN)
        {
          sprintf(e, "Lid Open");
        }
        else if (p == MagError_NOPAN)
        {
          sprintf(e, "Place pan properly");
        }
        // else if (p == MagError_UNDCURR)
        // {
        //   sprintf(e, "Too Hot!");
        // }
        // Debug::printf("Magetron Paused due to Error\r\n");
        if (p != 0)
        {
          char data[20] = "MAG=PAUSE";
          BLE_SendData(data);
          Display_PrintError(DISP_MAG, e);
          Mag_Off();
          Display_stirrer(0);
          Display_stirrer_mag(0); // Dim all icons on Magetron Pause
          // Serial.printf("Magetron Paused due to Error\r\n");
          // AudioController_PlayFile(66);
          AudioController_PlayFile_Name("M Paused");
          flag_PauseMagPogoPins = 1;
          flag_FryStartRunning_Mag = 0;
          count = 0;
        }
        // added as continues swing when fault fluctuates
        // delay(250);
      }
      if (FryStartSecs_Mag == 0)
      {
        Mag_Off();
        AudioController_PlayFile_Name("M_Stopped");
        flag_FryStartRunning_Mag = 0;
        mag_pause_power = 0;
        magon_first = 0;
        flag_Frypowerortime_mag = 0;
        magon_first = 0;
        audio_playseq = 0;
        Mag_Power = 100; // if users want to save last power option please remove this line
        BLE_SendData("MAGFRYSTART=STOP");
        Display_PrintFry(DISP_MAG, " Set time", "Microwave");
      }
    }
    else
    {
      if (flag_PauseMagPogoPins) // checking error is reslove or not
      {
        static uint8_t Last_Error = 0;
        // static uint16_t count=0;
        if (Check_LimitandPogoPins() == 0)
        {
          char data[50] = "";
          sprintf(data, "MAGPROCESSTIME=%d", FryStartSecs_Mag);
          BLE_SendData(data);
          // BLE_SendData("MAGQUICKSTART=START");

          // QuickStartSecs_Mag=180;
          // TODO :Mag Start
          // if(digitalRead(STIRRER_ADC) == HIGH)
          {

            // Mag_On();
            magon_first = 0;
            audio_playseq = 0;
            Display_PrintTimeMin(DISP_MAG, FryStartSecs_Mag);
            // Debug::printf("Magetron Started\r\n");
            // AudioController_PlayFile(65);
            // AudioController_PlayFile_Name("microwave_beep");
            // //AudioController_PlayFile_Name("M Started");
            // AudioController_PlayFile_Name("check_food");
            // delay(2000);
            flag_PauseMagPogoPins = 0;
            flag_FryStartRunning_Mag = 1;
          }

          // added as continues swing when fault fluctuates
          // delay(500);
          count = 0;
        }
        // if (Check_LimitandPogoPins() != 0)
        else if (Last_Error != Check_LimitandPogoPins())
        {
          Last_Error = Check_LimitandPogoPins();
          char data[20] = "MAG=PAUSE";
          BLE_SendData(data);

          // TODO :Mag Stop
          uint8_t p = Check_LimitandPogoPins();
          char e[20] = "";

          // Debug::printf("Error %d\r\n", p);

          // 0 = all ok
          // 1 = Pogo Pin 1 prob
          // 2 = Pogo Pin 2 prob
          // 3 = Pogo Pin 3 prob
          // 4 = Limit 1 Prob
          // 5 = Limit 2 Prob
          // 6 = multi prob

          // if (p <= 3)
          // {
          //   sprintf(e, "PogoPin %d", p);
          // }
          // else if (p == 4 || p == 5)
          // {
          //   sprintf(e, "Limit %d", p - 3);
          // }
          // else
          // {
          //   sprintf(e, "Multiple");
          // }
          if (p == MagError_LEFT_ADJ)
          {
            sprintf(e, "Align Left");
          }
          else if (p == MagError_RIGHT_ADJ)
          {
            sprintf(e, "Align Right");
          }
          else if (p == MagError_CENTER_ADJ)
          {
            sprintf(e, "Align Center");
          }
          else if (p == MagError_ALIGNMENT)
          {
            sprintf(e, "Align Pan");
          }
          else if (p == MagError_LID_OPEN)
          {
            sprintf(e, "Lid Open");
          }
          // else if (p == MagError_UNDCURR)
          // {
          //   sprintf(e, "Too Hot!");
          // }
          if (p != 0)
          {
            Display_PrintError(DISP_MAG, e);
          }
        }
        // if(count==2000 )
        // {
        //   count=0;
        //   // AudioController_PlayFile_Name("check_food");
        // }
        // count++;
      }
    }

    if ((flag_ButMagDet || flag_BleMagPause || flag_BleMagStart) && FryStartSecs_Mag >= 01)
    {
      if (flag_ButMagDet)
      {
        // Debug::println("flag_ButMagDet Detected");
        if (flag_FryStartRunning_Mag == 0)
        {
          flag_FryStartRunning_Mag = 1;
          magon_first = 0;
          flag_Frypowerortime_mag = 1;
        }
        else
        {
          flag_Frypowerortime_mag = !(flag_Frypowerortime_mag);
        }
        BLE_SendData("MAGFRYSTART=START");
        flag_ButMagDet = 0;
      }
      if (flag_BleMagStart)
      {
        flag_BleMagStart = 0;
        if (flag_FryStartRunning_Mag == 0)
        {
          flag_FryStartRunning_Mag = 1;
          magon_first = 0;
          flag_Frypowerortime_mag = 1;
        }
        BLE_SendData("MAGFRYSTART=START");
      }
      if (flag_BleMagPause)
      {
        flag_BleMagPause = 0;
        flag_Frypowerortime_mag = 0;
      }
      if (flag_Frypowerortime_mag == 0)
      {
        char data[20] = "MAGFRYSTART=PAUSE";
        BLE_SendData(data);
        mag_pause_power = 1;
        // TODO :Mag Stop
        Display_PrintMenu(DISP_MAG, "Pause");
        Mag_Off();
        // Debug::printf("Magetron Paused\r\n");
        // AudioController_PlayFile(66);
        AudioController_PlayFile_Name("M Paused");
        flag_FryStartRunning_Mag = 0;
      }
      else
      {
        char data[50] = "";
        sprintf(data, "MAGPROCESSTIME=%d", FryStartSecs_Mag);
        BLE_SendData(data);
        // TODO :Mag Start
        // if(digitalRead(STIRRER_ADC) == HIGH)
        {
          // Mag_On();
          flag_FryStartRunning_Mag = 1;
          magon_first = 0;
          audio_playseq = 0;
          mag_pause_power = 0;
          Display_PrintTimeMin(DISP_MAG, FryStartSecs_Mag);
          // Debug::printf("Magetron Started\r\n");
          // AudioController_PlayFile(65);
          // AudioController_PlayFile_Name("microwave_beep");
          // //AudioController_PlayFile_Name("M Started");
        }
      }
    }

    // if(flag_FryStartRunning_Mag==0 && flag_Frypowerortime_mag==0 &&  mag_pause_power==0)
    if (mag_pause_power == 0) // intial and run time to set microwave timer
    {
      if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
      {
        // Movement Dir
        if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
        {

          // DispMenu_Mag.up();
          if (FryStartSecs_Mag > 30)
          {
            FryStartSecs_Mag -= 30;
          }
        }
        // Neg Dir
        else
        {
          if (FryStartSecs_Mag < 360)
          {
            FryStartSecs_Mag += 30;
          }
        }
        LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
        Display_PrintTimeMin(DISP_MAG, FryStartSecs_Mag);
        if (flag_FryStartRunning_Mag)
        {
          char data[50] = "";
          sprintf(data, "MAGPROCESSTIME=%d", FryStartSecs_Mag);
          BLE_SendData(data);
          Debug::println(data);
        }
      }
    }

    if (/*digitalRead(STIRRER_ADC) == HIGH && */ magon_first == 0 && Check_LimitandPogoPins() == 0 && flag_FryStartRunning_Mag)
    {
      // delay(8);
      // Debug::print(" MAGON: ");
      magon_first = 1;
      Mag_On();
      audio_playseq = 0;
    }

    if (audio_playseq == 0 && magon_first == 1 && Check_LimitandPogoPins() == 0)
    {
      ply_cnt++;
      if (ply_cnt > 95)
      {
        audio_playseq = 1;
        AudioController_PlayFile_Name("M Started"); // Play Voice  if saved mode is Voice
        // AudioController_PlayFile_Name("M Started");
        ply_cnt = 0;
      }
    }

    // enter in power selection screen and come out timer screen
    if (flag_ButIndDet || flag_BleIndPause || flag_BleIndStart)
    {
      if (flag_FryStartRunning_Ind == 0)
      {
        flag_ButIndDet = 0;
        flag_FryStartRunning_Ind = 1;
        IndController_PowerOn(1);
        AudioController_PlayFile_Name("I Start");
        // Display_PrintMenu(DISP_IND, "Pause");
        BLE_SendData("FRYQUICKSTART=START");
      }
      if (flag_ButIndDet)
      {
        // Debug::println("flag_ButIndDet Detected");
        flag_ButIndDet = 0;
        // flag_QuickStartRunning_Ind = !(flag_QuickStartRunning_Ind);
        flag_QuickStartInd_PowerOrTime = !(flag_QuickStartInd_PowerOrTime);
      }
      if (flag_BleIndPause)
      {
        IndController_PowerOn(0);
        flag_BleIndPause = 0;
        flag_QuickStartRunning_Ind = 0;
        BLE_SendData("IND=PAUSE");
        Display_PrintMenu(DISP_IND, "Pause");
      }

      if (flag_BleIndStart)
      {
        IndController_PowerOn(1);
        flag_BleIndStart = 0;
        flag_QuickStartRunning_Ind = 1;
        char data[50] = "";
        sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
        BLE_SendData(data);
      }

      if (flag_QuickStartInd_PowerOrTime == 0)
      {
        Display_PrintPower(DISP_IND, Ind_Power);
      }
    }
    if (flag_BleQuickStart_Pause_FRY)
    {
      flag_BleQuickStart_Pause_FRY = 0;
      flag_FryStartRunning_Ind = 0;
      IndController_PowerOn(0);
      AudioController_PlayFile_Name("I Paused"); // Play Voice  if saved mode is Voice
      Display_PrintMenu(DISP_IND, "Pause");
      BLE_SendData("FRYQUICKSTART=PAUSE");
    }
    if (flag_BleQuickStart_Resume_FRY)
    {
      flag_BleQuickStart_Resume_FRY = 0;
      flag_FryStartRunning_Ind = 1;
      IndController_PowerOn(1);
      AudioController_PlayFile_Name("I Start");
      // Display_PrintMenu(DISP_IND, "Pause");

      BLE_SendData("FRYQUICKSTART=START");
    }
    // Debug::printf("%s\r\n",__FUNCTION__);
    // exit from this function to idle  if timer complete or user stop by long pressing the buttom
    if (flag_FryStartCompleted || flag_ButLongPressMagDet || flag_ButLongPressIndDet || flag_BleQuickStart_Stop_FRY)
    {
      power_count = 0;
      memset(Pan_type, 0, sizeof(Pan_type));
      flag_ButLongPressIndDet = 0;
      flag_ButLongPressMagDet = 0;
      flag_FryStartCompleted = 0;
      flag_FryStartRunning_Ind = 0;
      flag_FryStartRunning_Mag = 0;
      mag_pause_power = 0;
      update_data = 0;
      flag_BleQuickStart_Stop_FRY = 0;
      // flag_BleQuickStart_Stop_Ind = 0;
      FryStartSecs_Ind = 0;
      FryStartSecs_Mag = 0;
      flag_FryInMode = 0;
      Log_execution.Fry_mode = 0;
      warmtime_count = 0;
      waitthreshold_time = 0;
      BLE_SendData("FRYQUICKSTART=STOP");
      // TODO :Mag Stop
      // Debug::printf("Induction Stopped\r\n");
      // AudioController_PlayFile(70);
      AudioController_PlayFile_Name("I Stopped");
      flag_DispUpdateDisable_Ind = 0;
      flag_DispUpdateDisable_Mag = 0;

      DispMenu_Ind.menuLocation = 0;
      DispMenu_Mag.menuLocation = 0;
      if (flag_StirrerOn && Quickfrymode == 1)
      {
        fry_stirrer_run = 0;
        Quickfrymode = 0;
        Debug::println("Stirrer Stop ");
        StirrerOff();
        BLE_SendData("STIRRER=OFF");
      }
      //  if(flag_PumpOn &&flag_Pumpind)
      //   {
      //     flag_Pumpind=0;
      //     PumpOff();
      //   }
      // Ind_Power = 40;
      IndController_SetPower(Ind_Power);
      IndController_PowerOn(0);
      UpdateLog(2, flag_FryStartRunning_Ind, flag_FryStartRunning_Mag);
      Ble_livelog();
      Mag_Off();
      //  BLE_SendData("INDQUICKSTART=STOP");
      if (flag_FryselfromInd)
      {
        // DispMenu_Ind.up();
        // DispMenu_Ind.up();
        // DispMenu_Ind.up();
        // DispMenu_Ind.up();
        // DispMenu_Ind.menuLocation=0;
        // SimpleMenu *cur = DispMenu_Ind.next(-4);
        // if (cur != NULL)
        // {
        //   Display_PrintMenu(DISP_IND, cur->name);

        // }
        // DispMenu_Mag.menuLocation=0;
        SimpleMenu *cur1 = DispMenu_Mag.next(0);
        if (cur1 != NULL)
        {
          Display_PrintMenu(DISP_MAG, cur1->name);
        }
        flag_FryselfromInd = 0;
        statMachine_Ind.transitionTo(sm_ind_idle);
      }
      else
      {
        //  DispMenu_Mag.up();
        //  DispMenu_Mag.up();
        //  DispMenu_Mag.up();
        //  DispMenu_Mag.up();
        //  SimpleMenu *cur = DispMenu_Mag.next(-4);
        //  if (cur != NULL)
        //  {
        //    Display_PrintMenu(DISP_MAG, cur->name);
        //   }
        SimpleMenu *cur1 = DispMenu_Ind.next(0);
        if (cur1 != NULL)
        {
          Display_PrintMenu(DISP_IND, cur1->name);
        }
        flag_FryselfromMag = 0;
        statMachine_Mag.transitionTo(sm_mag_idle);
      }
    }

    // update the timer data on screen
    if ((flag_FryStartRunning_Ind) && (flag_QuickStartInd_PowerOrTime == 1))
    {
      static int16_t Last_FryStartSecs_Ind = -1;
      if (Last_FryStartSecs_Ind != FryStartSecs_Ind)
      {
        static uint32_t data_upload = 0;
        Last_FryStartSecs_Ind = FryStartSecs_Ind;
        Display_PrintTimeMin(DISP_IND, FryStartSecs_Ind);
        if (millis() - data_upload >= 900)
        {
          data_upload = millis();
          UpdateLog(2, flag_FryStartRunning_Ind, flag_FryStartRunning_Mag);
          // data_upload=millis();
          Ble_livelog();
          // if(Check_Limit()==0) //Maharshi
          if (Check_LimitandPogoPins() == 0)
          {
            count = 0;
            warm_count = 0;
          }
          else
          {
            count++;
            if (recoverythershold)
            {
              warm_count++;
            }
          }
          if (count == 900)
          {
            flag_FryStartCompleted = 1;
          }
          // if(power_count==7)
          // {
          //   power_count = 8;
          //   Ind_Power=40;
          //   IndController_SetPower(Ind_Power);
          //   quick_pan_detect=1;
          // }
          // else
          // {
          //  if(power_count<7)
          //  {
          //    power_count++;
          //  }
          //  if(power_count==6)
          //  {
          //    if(Indcontroller_IndCurr()>130)
          //    {
          //      strcpy(Pan_type,"SS");
          //    }
          //     else
          //    {
          //      strcpy(Pan_type,"AL");
          //     }
          //   }
          // }
        }
        // Debug::printf("pan= %d \n",digitalRead(STIRRER_PIN));
      }
    }
    // if encoder changed
    // increase/Decrease power of induction
    if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
    {
      static uint32_t data_in_pos = 0, data_in_neg = 0;
      // Movement Dir
      if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
      {
        // if (flag_QuickStartRunning_Ind == 1)
        if (flag_QuickStartInd_PowerOrTime == 1)
        {
          // DispMenu_Mag.up();
          // if (QuickStartSecs_Ind > 10)
          // {
          //   if(millis()-data_in_neg>500)
          //        enc_fastnegind=0;
          //   if(enc_fastnegind==0)
          //   {
          //     data_in_neg = millis();
          //   }
          //   enc_fastnegind++;
          //    if(enc_fastnegind>2)
          //   {

          //     {
          //      if(QuickStartSecs_Ind>70)
          //      {
          //       QuickStartSecs_Ind -=70;
          //      }
          //      else
          //       QuickStartSecs_Ind -=10;
          //     }
          //     enc_fastnegind=0;
          //    //  data_in_neg= millis();
          //   }
          //   else
          //     QuickStartSecs_Ind -= 10;
          //   Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
          // }
        }
        else
        {
          // Mag Power Adjustment
          if (Ind_Power > 10)
          {
            Ind_Power -= 10;
          }
          else
          {
            Ind_Power = 0;
          }
#ifdef DUBAI_DEVICE
          Prev_Ind_Power = Ind_Power;
#endif
          Display_PrintPower(DISP_IND, Ind_Power);

          IndController_SetPower(Ind_Power);
          char data[50] = "";
          sprintf(data, "INDPOWER=%d", Ind_Power);
          //  BLE_SendData(data);
        }
      }
      // Neg Dir
      else
      {
        // if (flag_QuickStartRunning_Ind == 1)
        if (flag_QuickStartInd_PowerOrTime == 1)
        {
        }
        else
        {

          // Ind Power Adjustment
          if (Ind_Power < 100)
          {
            Ind_Power += 10;
          }
          else
          {
            Ind_Power = 100;
          }
#ifdef DUBAI_DEVICE
          if (flag_MagOn && Ind_Power > 40)
          {
            Prev_Ind_Power = Ind_Power;
            Ind_Power = 40;
          }

#endif
          Display_PrintPower(DISP_IND, Ind_Power);
          IndController_SetPower(Ind_Power);
          char data[50] = "";
          sprintf(data, "INDPOWER=%d", Ind_Power);
          // BLE_SendData(data);
        }
        // DispMenu_Mag.down();
      }

      if (flag_QuickStartRunning_Ind == 1)
      {
        // Send Update to BLE
        char data[50] = "";
        sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
        BLE_SendData(data);
        //
      }
      else
      {
        // Send Update to BLE
        char data[50] = "";
        sprintf(data, "INDPOWER=%d", Ind_Power);
        BLE_SendData(data);
        //
      }

      LastEncVal_Ind = Read_EncoderVal(ENC_IND);
    }

    if (flag_FryStartRunning_Mag && flag_Frypowerortime_mag)
    {

      static uint16_t Last_FryStartSecs_Mag = 0;
      if (Last_FryStartSecs_Mag != FryStartSecs_Mag)
      {
        static uint32_t data_upload = 0;
        Last_FryStartSecs_Mag = FryStartSecs_Mag;
        if (flag_MagError_UNDCURR == 0)
        {
          // enc_fastnegmag=0;
          Display_PrintTimeMin(DISP_MAG, FryStartSecs_Mag);
        }
        else
        {
          Display_PrintError(DISP_MAG, "Too Hot!");
        }
        if (millis() - data_upload >= 1000 && flag_FryStartRunning_Ind)
        {
          data_upload = millis();
          UpdateLog(2, flag_FryStartRunning_Ind, flag_FryStartRunning_Mag);
          Ble_livelog();
          // data_upload=millis();
        }
        // Debug::printf("oncounter=%d\n",ontime_counter);
      }
    }

    // increase/Decrease power of Magnetron/microwave
    if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
    {
      static uint32_t data_in_pos = 0, data_in_neg = 0;
      if (mag_pause_power == 1)
      {
        // Movement Dir
        if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
        {

          if (flag_Frypowerortime_mag == 1)
          {
            // DispMenu_Mag.up();
            // Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
          }
          else
          {
            // Mag Power Adjustment
            if (Mag_Power > 20)
            {
              Mag_Power -= 20;
            }
            else
            {
              Mag_Power = 0;
            }
            Display_PrintPower(DISP_MAG, Mag_Power);
          }
        }
        // Neg Dir
        else
        {
          if (flag_Frypowerortime_mag == 1)
          {
          }
          else
          {
            if (Mag_Power < 80)
            {
              Mag_Power += 20;
            }
            else
            {
              Mag_Power = 100;
            }
            Display_PrintPower(DISP_MAG, Mag_Power);
          }
          // DispMenu_Mag.down();
        }

        if (flag_FryStartRunning_Mag == 1)
        {
          // Send Update to BLE
          // char data[50] = "";
          // sprintf(data, "MAGPROCESSTIME=%d", FryStartSecs_Mag);
          // BLE_SendData(data);
          // Debug::println(data);
          //
        }
        else
        {
          // Send Update to BLE
          char data[50] = "";
          sprintf(data, "MAGPOWER=%d", Mag_Power);
          BLE_SendData(data);
          //
        }
        LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
      }
    }

    if (flag_BleProcessTimeChanged_Mag)
    {
      flag_BleProcessTimeChanged_Mag = 0;
      if (flag_FryStartRunning_Mag && flag_Frypowerortime_mag)
      {
        FryStartSecs_Mag += BleProcessTimeValue_Mag;
        if (FryStartSecs_Mag > 360)
        {
          FryStartSecs_Mag = 360;
        }
      }
      char data[50] = "";
      sprintf(data, "MAGPROCESSTIME=%d", FryStartSecs_Mag);
      BLE_SendData(data);
    }
  }
}
// function for controlling the volume of the speakers
void SM_Func_Volume_Mag()
{
  // Check if volume is -1, which means it hasn't been set yet
  if (Volume == -1)
  {
    Volume = Nvs_VolumeHandler(0, false); // Retrieve saved volume from NVS on the first run
    UpdateGainFromVolume();
    Display_PrintVolume(DISP_MAG, Volume); // Display the saved volume and audio mode
  }

  // Check if the encoder value has changed
  if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
  {
    if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
    { // Decreasing volume
      if (Volume > 0)
      {
        Volume--;
        UpdateGainFromVolume();
        Display_PrintVolume(DISP_MAG, Volume); // Update display
      }
    }
    else
    { // Increasing volume
      if (Volume < 10)
      {
        Volume++;
        UpdateGainFromVolume();
        Display_PrintVolume(DISP_MAG, Volume); // Update display
      }
    }

    LastEncVal_Mag = Read_EncoderVal(ENC_MAG); // Update last encoder value
    AudioController_PlayFile_Name("Beep");     // Pass the buffer to the function
  }
  // Handle long press to save and exit
  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet)
  {
    Nvs_VolumeHandler(Volume, true); // Save the updated volume to NVS

    flag_ButLongPressMagDet = 0;

    // Reset flags and transition states
    flag_DispUpdateDisable_Mag = 0;
    flag_volume = 0;

    SimpleMenu *cur = DispMenu_Ind.next(0);
    if (cur != NULL)
    {
      Display_PrintMenu(DISP_MAG, cur->name);
    }
    statMachine_Mag.transitionTo(sm_mag_idle);
    return;
  }
}
void SM_Func_Volume_Ind()
{
  // Check if volume is -1, which means it hasn't been set yet
  if (Volume == -1)
  {
    Volume = Nvs_VolumeHandler(0, false);  // Retrieve saved volume from NVS on the first run
    Display_PrintVolume(DISP_IND, Volume); // Display the saved volume
  }
  // Check if the encoder value has changed
  if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
  {
    if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
    { // Decreasing volume
      if (Volume > 0)
      {
        Volume--;
        Display_PrintVolume(DISP_IND, Volume); // Update display
      }
    }
    else
    { // Increasing volume
      if (Volume < 10)
      {
        Volume++;
        Display_PrintVolume(DISP_IND, Volume); // Update display
      }
    }

    LastEncVal_Ind = Read_EncoderVal(ENC_IND); // Update last encoder value
    AudioController_PlayFile_Name("Beep");     // Pass the buffer to the function
  }
  // Handle long press to save and exit
  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet)
  {
    Nvs_VolumeHandler(Volume, true); // Save the updated volume to NVS

    flag_ButLongPressIndDet = 0;

    // Reset flags and transition states
    flag_DispUpdateDisable_Ind = 0;
    flag_volume = 0;

    SimpleMenu *cur = DispMenu_Ind.next(0);
    if (cur != NULL)
    {
      Display_PrintMenu(DISP_IND, cur->name);
    } // Show menu
    statMachine_Ind.transitionTo(sm_ind_idle); // Transition to idle state
    return;
  }
}
void SM_Func_Info_Ind()
{
  // Display_PrintFirmwareVersion(DISP_IND); // Update display // Update last encoder value
  if (flag_ButLongPressIndDet)
  {
    flag_ButLongPressIndDet = 0;
    flag_DispUpdateDisable_Ind = 0;
    Display_ShowMenu();
    Display_PrintMenu(DISP_IND, "Start");
    Display_PrintTimeMin(DISP_IND, 240);
    statMachine_Ind.transitionTo(sm_ind_idle);
    return;
  }
}
void SM_Func_Info_Mag()
{
  // Display_PrintFirmwareVersion(DISP_MAG); // Update display
  if (flag_ButLongPressMagDet)
  {
    flag_ButLongPressMagDet = 0;
    flag_DispUpdateDisable_Mag = 0;
    Display_PrintMenu(DISP_MAG, "Start");
    Display_PrintTimeMin(DISP_MAG, 240);
    Display_ShowMenu();

    statMachine_Mag.transitionTo(sm_mag_idle);
    return;
  }
}
void SM_Func_RecipeSel()
{

  static uint8_t last_cur_recipe_sel_index = 0;
  static bool WaitPrinted = 0;

  if (Spiffs_write_protected_ble == 0)
  {
    // For Back to idle
    if (flag_ButLongPressIndDet || flag_ButLongPressMagDet) // exit to idle function and resetting the flags
    {
      flag_ButLongPressIndDet = 0;
      flag_ButLongPressMagDet = 0;

      flag_DispUpdateDisable_Ind = 0;
      flag_DispUpdateDisable_Mag = 0;
      Log_execution.recipe_mode = 0;
      Log_execution.Ingredient_mode = 0;
      Log_execution.Cooking_mode = 0;
      flag_RecipeInMode = 0;

      // Debug::printf("%d\r\n", __LINE__);

      Display_ShowMenu();
      if (flag_RecipeSelfromInd == 1)
      {
        statMachine_Ind.transitionTo(sm_ind_idle);
        statMachine_Mag.transitionTo(sm_mag_idle);
      }
      else
      {
        statMachine_Mag.transitionTo(sm_mag_idle);
        statMachine_Ind.transitionTo(sm_ind_idle);
      }
      flag_RecipeSelfromMag = 0;
      flag_RecipeSelfromInd = 0;
      return;
    }
    // Check if no recipes are available
    if (recipefiles_count == 0)
    {
      Display_PrintMenu(DISP_IND, "No Recipe");
      Display_PrintMenu(DISP_MAG, "No Recipe");
      return;
    }

    if (((flag_RecipeSelfromInd) && (statMachine_Mag.currentState != sm_mag_idle->index)) || ((flag_RecipeSelfromMag) && (statMachine_Ind.currentState != sm_ind_idle->index))) // if user take longer time to select option
    {
      if (WaitPrinted == 0)
      {
        if (flag_RecipeSelfromInd) // selected using induction screen
        {
          Debug::printf("%d\r\n", __LINE__);
          Display_PrintMenu(DISP_IND, "Wait");
        }
        else
        {
          Serial.printf("%d\r\n", __LINE__);
          Display_PrintMenu(DISP_MAG, "Wait");
        }
        WaitPrinted = 1;
      }
    }
    else
    {
      if (WaitPrinted)
      {
        WaitPrinted = 0;

        Display_PrintRecipe(DISP_IND, recipe_names[cur_recipe_sel_index]);
        Display_PrintRecipe(DISP_MAG, recipe_names[cur_recipe_sel_index]);
        // AudioController_PlayFile_Name(recipe_audio1[cur_recipe_sel_index]);
      }
      // if user select recipe by clicking on magnetron display
      if (flag_ButMagDet)
      {
        flag_ButMagDet = 0;

        //  AudioController_PlayFile_Name(recipe_audio2[cur_recipe_sel_index]);
        Recipe_ReadFileIntoBuf(cur_recipe_sel_index);
        Recipe_ParseJSON();
        if (strlen(recipe_audioname) > 1)
        {
          Debug::println(recipe_audioname);
          recipe_audioname[strlen(recipe_audioname) - 1] = '\0';
          sprintf(audio_sendfile, "audio_name=%s", recipe_audioname);
          //  BLE_SendData(audio_sendfile);
          memset(recipe_audioname, 0, sizeof(recipe_audioname));
        }

        char data[50] = "";
        sprintf(data, "RECIPE=%s", recipe_names[cur_recipe_sel_index]);
        Debug::printf("Ble Data is %s\r\n", data);
        BLE_SendData(data);

        if (flag_RecipeSelfromInd == 1)
        {
          Log_execution.recipe_mode = 0;
          Log_execution.Ingredient_mode = 1;
          statMachine_Ind.transitionTo(sm_ind_recipeingredients);
          cur_audio_index = 0;
        }
        else
        {
          Log_execution.recipe_mode = 0;
          Log_execution.Ingredient_mode = 1;
          statMachine_Mag.transitionTo(sm_mag_recipeingredients);
          cur_audio_index = 0;
        }
      }
      else if (flag_ButIndDet) // if user select recipe by clicking on magnetron display
      {
        flag_ButIndDet = 0;

        // AudioController_PlayFile_Name(recipe_audio2[cur_recipe_sel_index]);

        Recipe_ReadFileIntoBuf(cur_recipe_sel_index);
        Recipe_ParseJSON();
        if (skip_ingredients)
        {
          if (recipeInstructions_counts >= 2)
          {
            cur_instruction_sel_index = instructionindex; // Skip to second instruction (step 2)
            struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime = indElapsedTime;
            struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime = magElapsedTime;
            Debug::printf(
                "Forcing recipe start at instruction index %d (step %d)\n"
                "IndElapsedTime: %d ms, MagElapsedTime: %d ms\n",
                cur_instruction_sel_index, cur_instruction_sel_index + 1,
                indElapsedTime, magElapsedTime);
          }
        }
        if (strlen(recipe_audioname) > 1)
        {
          sprintf(audio_sendfile, "audio_name=%s", recipe_audioname);
          recipe_audioname[strlen(recipe_audioname) - 1] = '\0';
          BLE_SendData(audio_sendfile);
          Debug::println(recipe_audioname);
          memset(recipe_audioname, 0, sizeof(recipe_audioname));
        }
        char data[50] = "";
        sprintf(data, "RECIPE=%s", recipe_names[cur_recipe_sel_index]);
        Debug::printf("Ble Data is %s\r\n", data);
        BLE_SendData(data);
        if (flag_RecipeSelfromInd == 1)
        {
          last_cur_ingre_sel_index = -1;
          Log_execution.recipe_mode = 0;
          Log_execution.Ingredient_mode = 1;
          statMachine_Ind.transitionTo(sm_ind_recipeingredients);
          cur_audio_index = 0;
        }
        else
        {
          last_cur_ingre_sel_index = -1;
          Log_execution.recipe_mode = 0;
          Log_execution.Ingredient_mode = 1;
          statMachine_Mag.transitionTo(sm_mag_recipeingredients);
          cur_audio_index = 0;
        }
      }

      if (flag_RecipeSelfromInd) // recipe selecting from induction display
      {
        if (statMachine_Ind.executeOnce)
        {
          Display_PrintRecipe(DISP_MAG, recipe_names[cur_recipe_sel_index]);
          Display_PrintRecipe(DISP_IND, recipe_names[cur_recipe_sel_index]);
          last_cur_ingre_sel_index = -1;
          Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
          Display_PrintPower(DISP_IND, Ind_Power);
          Mag_Power = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnPower;
          Display_PrintPower(DISP_MAG, Mag_Power);
          Display_PrintTimeMin(DISP_MAG, 0);
          Display_PrintTimeMin(DISP_IND, 0);

          // AudioController_PlayFile_Name(recipe_audio1[cur_recipe_sel_index]);
        }
      }
      else if (flag_RecipeSelfromMag) //// recipe selecting from magnetron display
      {
        if (statMachine_Mag.executeOnce)
        {
          Display_PrintRecipe(DISP_IND, recipe_names[cur_recipe_sel_index]);
          Display_PrintRecipe(DISP_MAG, recipe_names[cur_recipe_sel_index]);
          last_cur_ingre_sel_index = -1;
          Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
          Display_PrintPower(DISP_IND, Ind_Power);
          Mag_Power = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnPower;
          Display_PrintPower(DISP_MAG, Mag_Power);
          Display_PrintTimeMin(DISP_MAG, 0);
          Display_PrintTimeMin(DISP_IND, 0);

          // AudioController_PlayFile_Name(recipe_audio1[cur_recipe_sel_index]);
        }
      }

      // Debug::printf("cur_recipe_sel_index %d \r\n",cur_recipe_sel_index);
      flag_DispUpdateDisable_Ind = 1;
      flag_DispUpdateDisable_Mag = 1;
      // if encoder changed
      // list recipe
      if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
      {
        // Debug::printf("%d\r\n", __LINE__);
        // Movement Dir
        if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
        {
          if (cur_recipe_sel_index > 0)
          {
            cur_recipe_sel_index--;
          }
        }
        else
        {
          if (cur_recipe_sel_index < (recipefiles_count - 1))
          {
            cur_recipe_sel_index++;
          }
        }
        LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
      }
      // if encoder changed
      else if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
      {
        // Debug::printf("%d\r\n", __LINE__);
        // Movement Dir
        if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
        {
          if (cur_recipe_sel_index > 0)
          {
            cur_recipe_sel_index--;
          }
        }
        else
        {
          if (cur_recipe_sel_index < (recipefiles_count - 1))
          {
            cur_recipe_sel_index++;
          }
        }
        LastEncVal_Ind = Read_EncoderVal(ENC_IND);
      }

      // print recipe name to display if index change
      if (last_cur_recipe_sel_index != cur_recipe_sel_index)
      {
        last_cur_recipe_sel_index = cur_recipe_sel_index;
        Display_PrintRecipe(DISP_MAG, recipe_names[cur_recipe_sel_index]);
        Display_PrintRecipe(DISP_IND, recipe_names[cur_recipe_sel_index]);
      }
    }
  }
}

/*
load the ingredient of selected recipe and tranist
to cooking function SM_Func_RecipeCooking()
*/

void SM_Func_RecipeIngredients()
{
  static uint8_t last_cur_ingre_sel_index = 0;
  static int count = 0;

  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet || flag_BleButLongPressIndDet)
  {
    flag_ButLongPressIndDet = 0;
    flag_ButLongPressMagDet = 0;
    flag_BleButLongPressIndDet = 0;
    cur_ingre_sel_index = 0;
    last_cur_ingre_sel_index = -1;

    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    Log_execution.recipe_mode = 0;
    Log_execution.Ingredient_mode = 0;
    Log_execution.Cooking_mode = 0;

    flag_RecipeInMode = 0;

    Display_ShowMenu();
    BLE_SendData("stop=100");
    if (flag_RecipeSelfromInd == 1)
    {
      statMachine_Ind.transitionTo(sm_ind_idle);
    }
    else
    {
      statMachine_Mag.transitionTo(sm_mag_idle);
    }
    return;
  }

  if (flag_RecipeSelfromInd)
  {
    if (statMachine_Ind.executeOnce)
    {
      char data[20] = "";
      sprintf(data, "INGRE=%d", cur_ingre_sel_index);
      Display_PrintIngredient(DISP_MAG, cur_ingre_sel_index + 1, recipeIngredients_counts, struct_recipeIngredients[cur_ingre_sel_index].title);
      Display_PrintWeight(DISP_IND, struct_recipeIngredients[cur_ingre_sel_index].weight);
      cur_audio_index = 0;
    }
  }
  else
  {
    if (statMachine_Mag.executeOnce)
    {
      char data[20] = "";
      sprintf(data, "INGRE=%d", cur_ingre_sel_index);
      BLE_SendData(data);
      Display_PrintIngredient(DISP_MAG, cur_ingre_sel_index + 1, recipeIngredients_counts, struct_recipeIngredients[cur_ingre_sel_index].title);
      Display_PrintWeight(DISP_IND, struct_recipeIngredients[cur_ingre_sel_index].weight);
      cur_audio_index = 0;
    }
  }

  // Handle encoder rotation for ingredient selection
  if (flag_RecipeSelfromInd || flag_RecipeSelfromMag || flag_RecipeSelfromBle)
  {
    if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
    {
      if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
      {
        if (cur_ingre_sel_index > 0)
        {
          cur_ingre_sel_index--;
        }
      }
      else
      {
        if (cur_ingre_sel_index < (recipeIngredients_counts - 1))
        {
          cur_ingre_sel_index++;
        }
      }
      LastEncVal_Ind = Read_EncoderVal(ENC_IND);
    }
    if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
    {
      if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
      {
        if (cur_ingre_sel_index > 0)
        {
          cur_ingre_sel_index--;
        }
      }
      else
      {
        if (cur_ingre_sel_index < (recipeIngredients_counts - 1))
        {
          cur_ingre_sel_index++;
        }
      }
      LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
    }
  }

  // Update display and audio when ingredient index changes
  if (last_cur_ingre_sel_index != cur_ingre_sel_index)
  {
    last_cur_ingre_sel_index = cur_ingre_sel_index;
    char data[20] = "";
    sprintf(data, "INGRE=%d", cur_ingre_sel_index);
    BLE_SendData(data);
    Display_PrintIngredient(DISP_MAG, cur_ingre_sel_index + 1, recipeIngredients_counts, struct_recipeIngredients[cur_ingre_sel_index].title);
    Display_PrintWeight(DISP_IND, struct_recipeIngredients[cur_ingre_sel_index].weight);
    cur_audio_index = 0;
  }

  // Handle audio playback
  if (cur_audio_index < 4 && Spiffs_write_protected_ble == 0 && AudioController_IsPlaying() == false)
  {
    Spiffs_write_protected = 1;
    if (cur_audio_index == 0)
    {
      AudioController_Stop();
      AudioController_PlayFile_Name(struct_recipeIngredients[cur_ingre_sel_index].audioP);
    }
    else if (cur_audio_index == 1)
    {
      AudioController_Stop();
      AudioController_PlayFile_Name(struct_recipeIngredients[cur_ingre_sel_index].audioI);
    }
    else if (cur_audio_index == 2)
    {
      AudioController_Stop();
      AudioController_PlayFile_Name(struct_recipeIngredients[cur_ingre_sel_index].audioQ);
    }
    else
    {
      AudioController_PlayFile_Name(struct_recipeIngredients[cur_ingre_sel_index].audioU);
    }
    cur_audio_index++;
    Spiffs_write_protected = 0;
  }
  else
  {
    count++;
  }

  // Transition to cooking on single button press from any ingredient
  if (flag_ButMagDet || flag_ButIndDet || flag_BleButtonPressed || skip_ingredients)
  {
    if (skip_ingredients)
    {
      skip_ingredients = false;
    }
    if (flag_BleButtonPressed)
    {
      flag_BleButtonPressed = 0;
    }
    if (flag_ButMagDet)
    {
      flag_ButMagDet = 0;
    }
    if (flag_ButIndDet)
    {
      flag_ButIndDet = 0;
    }

    cur_ingre_sel_index = 0;
    last_cur_ingre_sel_index = 0;

    if (flag_RecipeSelfromInd == 1)
    {
      cur_audio_index = 0;
      Log_execution.recipe_mode = 0;
      Log_execution.Ingredient_mode = 0;
      Log_execution.Cooking_mode = 1;
      idle = 0;

      flag_RecipeInstructionCompleted_Ind = 0;
      flag_RecipeInstructionCompleted_Mag = 0;
      RecipeInstructionSecs_Mag = 0;
      RecipeInstructionSecs_Ind = 0;
      flag_ProcessBusy = 0;
      if (category == 0)
      {
        statMachine_Ind.transitionTo(sm_ind_recipecooking);
      }
      else
      {
        recoverythershold = 0;
        statMachine_Ind.transitionTo(sm_ind_frycooking);
      }
      Debug::println("ind...");
    }
    else
    {
      cur_audio_index = 0;
      Log_execution.recipe_mode = 0;
      Log_execution.Ingredient_mode = 0;
      Log_execution.Cooking_mode = 1;
      if (category == 0)
      {
        statMachine_Mag.transitionTo(sm_mag_recipecooking);
      }
      else
      {
        recoverythershold = 0;
        statMachine_Mag.transitionTo(sm_mag_frycooking);
      }
      Debug::println("mag...");
    }
  }
}

/*
this function execute the cooking step according recipe json
checking any error in microwave or induction
*/
void SM_Func_RecipeCooking()
{
  static bool flag_PauseMagPogoPins = 0, flag_PauseMagUser = 0;
  static bool flag_PauseIndUser = 0;
  static uint16_t wait_count = 0;
  static uint32_t last_log_time = 0;
  static bool flag_StirrerPumpScreenActive_mag = 0, flagstirrer = 0, flagpump = 0, flag_StirrerPumpScreenActive_ind = 0;
  static uint8_t index_StirrerPumpScreen = 0;
  static int8_t stirrer_enc = 0, power_count = 0;
  static bool flag_RecipeLogged = false;
  static bool last_flag_PumpOn = true;
  static bool flag_LowVoltageReduced_recipe = 0;
  static uint16_t Ind_Power_BeforeReduce_recipe = 0;
  static uint32_t last_voltage_second_tick = 0;
  static uint16_t low_voltage_seconds_count = 0;
  static uint8_t low_voltage_zone = 0;
  static uint8_t low_voltage_timer_added_level = 0;
  static int last_low_voltage_instruction_index = -1;
  static bool recipePumpSplitActive = false;
  static uint16_t recipePumpRemainingUnits = 0;
  static uint32_t recipePumpStartMs = 0;
  static uint32_t recipePumpNextMs = 0;
  static uint16_t recipePumpWindowSec = 0;
  static int recipePumpInstructionIndex = -1;
  // FIX: Non-blocking wait phase state (replaces blocking while loop)
  static bool flag_WaitPhaseActive = false;
  static int wait_elapsed = 0;
  static int wait_target = 0;
  static uint32_t wait_last_tick = 0;
  // FIX: Induction OFF->ON pulse across a back-to-back step boundary was
  // leaving the induction driver stuck reporting baseline current for the
  // entire following step (no ramp), even though power/PowerOn(1) were
  // called. Root cause: the step-completion path called
  // IndController_PowerOn(0) and, one loop tick later (now that actuation
  // is no longer gated behind sequential audio playback), the next step's
  // start path called IndController_PowerOn(1) again -- an OFF->ON pulse
  // with ~zero real elapsed time, which the driver doesn't handle well.
  // This flag lets the completion block leave induction physically running
  // across such a boundary (only adjusting SetPower if wattage actually
  // changes) and tells the next step's start block not to re-issue
  // PowerOn(1) redundantly.
  static bool flag_IndContinuousAcrossStep = false;

  // FIX: Single shared buffer — no re-declarations inside nested scopes
  char data[100];

  // ----------------------------------------------------
  // Recipe closed-lid safety gate
  // If this recipe step requires lid closed (lid_Open == 0),
  // induction, magnetron and pump must stay OFF whenever lid is open.
  // Timers pause because running flags are cleared.
  // When lid closes again, power resumes from remaining timers.
  // ----------------------------------------------------
  static bool recipeClosedLidPauseActive = false;
  static uint32_t recipeClosedLidAudioMs = 0;

  bool recipeStepNeedsClosedLid = (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0);
  bool recipeLidIsOpen = (Check_LimitandPogoPins() == MagError_LID_OPEN);

  bool recipeStartOrRunActive =
      flag_ProcessBusy ||
      flag_BleButtonPressed ||
      flag_ButMagDet ||
      flag_ButIndDet ||
      flag_RecipeInstructionRunning_Ind ||
      flag_RecipeInstructionRunning_Mag ||
      recipePumpSplitActive ||
      flag_PumpOn ||
      flag_PurgeOn;

  if (recipeStepNeedsClosedLid && recipeLidIsOpen && recipeStartOrRunActive)
  {

    if (flag_PumpOn || flag_PurgeOn)
    {
      PumpOff();
      flag_PurgeOn = 0;
      Display_pump(0);
      Display_pump_mag(0);
      Display_purge(0);
      Display_purge_mag(0);
      BLE_SendData("PUMP=OFF");
    }

    flag_RecipeInstructionRunning_Ind = 0;
    flag_RecipeInstructionRunning_Mag = 0;
    flag_ProcessPauseMag = 1;

    // Do not use flag_PauseMagPogoPins here.
    // That flag belongs to normal microwave error handling and can leave
    // the induction display stuck on the old error text.

    idle = 0;
    wait_time = 0;
    warm_time = 0;

    uint32_t now = millis();
    if (!recipeClosedLidPauseActive)
    {
      Debug::println("[RECIPE LID] Lid open in close-lid step. Ind/Mag/Pump paused.");
      BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
      Display_PrintError(DISP_MAG, "Lid open");
      Display_PrintError(DISP_IND, "Lid open");
      AudioController_PlayFile_Name("closelid");
      recipeClosedLidAudioMs = now;
    }
    else if (now - recipeClosedLidAudioMs > 20000UL)
    {
      AudioController_PlayFile_Name("closelid");
      recipeClosedLidAudioMs = now;
    }

    recipeClosedLidPauseActive = true;

    // Do not allow pump scheduler or power logic to run while lid is open.
    return;
  }

  if (recipeClosedLidPauseActive && recipeStepNeedsClosedLid && !recipeLidIsOpen)
  {
    recipeClosedLidPauseActive = false;
    flag_ProcessPauseMag = 0;

    Debug::println("[RECIPE LID] Lid closed. Recipe display restored.");
    BLE_SendData("MAG_RUN=START,IND_RUN=START,");

    // Restore the normal recipe screen on both knobs after the error clears.
    Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
    Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);

    if (RecipeInstructionSecs_Ind > 0)
    {
      Display_PrintTimeMin(DISP_IND, RecipeInstructionSecs_Ind);
    }
    if (RecipeInstructionSecs_Mag > 0)
    {
      Display_PrintTimeMin(DISP_MAG, RecipeInstructionSecs_Mag);
    }

    // If instruction had already started, resume only the parts with remaining time.
    // If instruction had not started yet, the normal start block below will run.
    if (flag_ProcessBusy)
    {
      if (RecipeInstructionSecs_Ind > 0 && struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime > 0)
      {
        Ind_Power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
        IndController_SetPower(Ind_Power);
        IndController_PowerOn(1);
        flag_RecipeInstructionRunning_Ind = 1;
        Display_PrintPower(DISP_IND, Ind_Power);
      }

      if (RecipeInstructionSecs_Mag > 0 && struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0)
      {
        Mag_Power = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnPower;
        Mag_On();
        flag_RecipeInstructionRunning_Mag = 1;
        Display_PrintPower(DISP_MAG, Mag_Power);
      }

      if (recipePumpSplitActive && recipePumpRemainingUnits > 0)
      {
        recipePumpNextMs = millis() + 500UL;
      }
    }
  }

  // FIX: Handle non-blocking wait phase (replaces the blocking while loop under WAIT_TIME)
#ifdef WAIT_TIME
  if (flag_WaitPhaseActive)
  {
    if (flag_ButLongPressIndDet || flag_ButLongPressMagDet || flag_BleButLongPressIndDet)
    {
      // User aborted during wait phase
      StirrerOff();
      Mag_Off();
      flag_RecipeInstructionCompleted_Ind = 0;
      flag_RecipeInstructionCompleted_Mag = 0;
      flag_ButLongPressIndDet = 0;
      flag_ButLongPressMagDet = 0;
      flag_BleButLongPressIndDet = 0;
      flag_RecipeInstructionRunning_Mag = 0;
      flag_RecipeInstructionRunning_Ind = 0;
      flag_RecipeInstruction_idle = 1;
      flag_ProcessBusy = 0;
      idle = 0;
      wait_time = 0;
      warm_time = 0;
      RecipeInstructionSecs_Idle = 0;
      wait_count = 0;
      flag_WaitPhaseActive = false;
      wait_elapsed = 0;

      memset(data, 0, sizeof(data));
      sprintf(data, "INSTR_RUN=COMPLETE");
      BLE_SendData(data);
      Enc_Timechg = 0;
      cur_instruction_sel_index++;
      UpdateLog(1, 0, 0);

      if (cur_instruction_sel_index >= recipeInstructions_counts)
      {
        cur_instruction_sel_index = 0;
        last_cur_instruction_sel_index = 0;
        memset(data, 0, sizeof(data));
        sprintf(data, "RECIPE=COMPLETE");
        BLE_SendData(data);
        Log_execution.Cooking_mode = 0;
        Display_ShowMenu();
        if (flag_RecipeSelfromInd)
        {
          flag_RecipeInMode = 0;
          flag_DispUpdateDisable_Ind = 0;
          flag_DispUpdateDisable_Mag = 0;
          flag_RecipeInstruction_idle = 0;
          statMachine_Ind.transitionTo(sm_ind_idle);
        }
        else
        {
          flag_RecipeInMode = 0;
          flag_DispUpdateDisable_Ind = 0;
          flag_DispUpdateDisable_Mag = 0;
          flag_RecipeInstruction_idle = 0;
          statMachine_Mag.transitionTo(sm_mag_idle);
        }
      }
      return;
    }

    if (millis() - wait_last_tick >= 1000)
    {
      wait_last_tick = millis();
      wait_elapsed++;
      Debug::printf("Elapsed Time: %d seconds.\r\n", wait_elapsed);

      int cycle_time = wait_elapsed % 180;
      if (cycle_time < 135)
      {
        if (Mag_Power || Ind_Power)
        {
          Mag_Power = 0;
          Ind_Power = 0;
          Mag_Off();
          IndController_SetPower(Ind_Power);
          IndController_PowerOn(0);
        }
      }
      else if (cycle_time >= 135 && cycle_time < 150)
      {
        if (!Mag_Power)
        {
          if (Check_LimitandPogoPins() == MagError_LID_OPEN)
          {
            Mag_Off();
            Display_PrintError(DISP_MAG, "Lid open");
            AudioController_PlayFile_Name("check_food");
            StirrerOff();
          }
          else
          {
            Mag_On();
            Mag_Power = 100;
            Display_PrintPower(DISP_MAG, Mag_Power);
            speed_stirrer = Med;
            StirrerOn();
          }
        }
      }
      else if (cycle_time >= 150 && cycle_time < 180)
      {
        if (!Ind_Power)
        {
          Mag_Power = 0;
          Mag_Off();
          Ind_Power = 40;
          IndController_SetPower(Ind_Power);
          IndController_PowerOn(1);
          Display_PrintPower(DISP_IND, Ind_Power);
          StirrerOn();
        }
      }

      Display_PrintElapsedTime(DISP_IND, wait_elapsed);
      Display_PrintElapsedTime(DISP_MAG, wait_elapsed);

      if (wait_elapsed >= wait_target)
      {
        Debug::printf("Wait time completed.\r\n");
        Mag_Off();
        IndController_PowerOn(0);
        flag_WaitPhaseActive = false;
        wait_elapsed = 0;
      }
    }
    return; // yield back to loop() every iteration — non-blocking
  }
#endif
  // ----------------------------------------------------
// Recipe pump split scheduler
// Runs pump in small intervals instead of one full spray.
// 1 pump unit = 8.5 ml
// Example: pumpontime = 5 => 5 units => 42.5 ml
// First spray: 3 units
// Next spray after 5 sec: remaining 2 units
// ----------------------------------------------------
if (recipePumpSplitActive)
{
  // Stop scheduler if recipe instruction changed
  if (recipePumpInstructionIndex != cur_instruction_sel_index)
  {
    recipePumpSplitActive = false;
    recipePumpRemainingUnits = 0;
  }

  // Continue only if some pump quantity is still pending
  if (recipePumpSplitActive && recipePumpRemainingUnits > 0)
  {
    // Do not start next spray while current pump/purge is already running
    if (!flag_PumpOn && !flag_PurgeOn)
    {
      uint32_t now = millis();

      if ((int32_t)(now - recipePumpNextMs) >= 0)
      {
        uint16_t elapsed_sec = (uint16_t)((now - recipePumpStartMs) / 1000UL);
        uint16_t spray_units = 0;

        // After allowed pump window, spray all remaining units together
        if (elapsed_sec >= recipePumpWindowSec)
        {
          spray_units = recipePumpRemainingUnits;
        }
        else
        {
          // Normal interval spray = 3 units
          if (recipePumpRemainingUnits >= 3)
            spray_units = 3;
          else
            spray_units = recipePumpRemainingUnits;
        }

        float target_ml = (float)spray_units * 9.5f;
        uint16_t deci = mlToDeciSecsRecipe(target_ml, pump_health_factor);

        PumpStartDeciSecs(deci, PUMP_MODE_NORMAL);

        recipePumpRemainingUnits -= spray_units;

        Debug::printf("Recipe pump split spray: units=%d, ml=%.1f, remaining=%d\n",
                      spray_units, target_ml, recipePumpRemainingUnits);

        if (recipePumpRemainingUnits == 0)
        {
          recipePumpSplitActive = false;
        }
        else
        {
          recipePumpNextMs = now + 5000UL; // next spray after 5 sec
        }
      }
    }
  }
}

  if (Spiffs_write_protected_ble == 0)
  {
    // check warm and wait time
    if (struct_recipeInstructions[cur_instruction_sel_index].warm_time > 0 || struct_recipeInstructions[cur_instruction_sel_index].wait_time > 0)
    {
      if (RecipeInstructionSecs_Ind == 0 && RecipeInstructionSecs_Mag == 0 && flag_RecipeInstructionCompleted_Ind == 0 && flag_RecipeInstructionCompleted_Mag == 0 && cur_audio_index >= 2 || (flag_ProcessPauseMag == 1))
      {
        static uint16_t Last_RecipeInstructionSecs_Idle = 0;
        if (idle == 0)
        {
          warm_time = 0;
          wait_time = 0;
          if (warm_time == 0 && wait_time == 0)
          {
            flag_RecipeInstruction_idle = 1;
            wait_count = 0;

            if (flag_BleButtonPressed == true && (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == MagError_LID_OPEN) || (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == 0))
            {
              RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
            }
            else if (flag_BleButtonPressed == false)
            {
              // FIX: guard against underflow when cur_instruction_sel_index == 0
              if (cur_instruction_sel_index == 0)
                RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
              else
                RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index - 1].warm_time + struct_recipeInstructions[cur_instruction_sel_index - 1].wait_time;
            }
            else
            {
              RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
            }
            wait_time = 1;
            Ind_Power = 0;
            IndController_SetPower(Ind_Power);
            IndController_PowerOn(0);
            Display_PrintPower(DISP_IND, Ind_Power);
            Serial.printf("RecipeInstructionSecs_Ind1= %d %d \r\n", RecipeInstructionSecs_Ind, RecipeInstructionSecs_Idle);
          }
          if (RecipeInstructionSecs_Idle == 0)
          {
            Last_RecipeInstructionSecs_Idle = 0;
          }
          idle = 1;
        }
        else
        {
          if (Last_RecipeInstructionSecs_Idle != RecipeInstructionSecs_Idle)
          {
            wait_count++;
            if ((wait_count % 60 == 0 && flag_BleButtonPressed == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1) || (wait_count % 10 == 0 && flag_ProcessPauseMag == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1))
            {
              AudioController_PlayFile_Name("openlid");
            }
            else if ((wait_count % 60 == 0 && flag_BleButtonPressed == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0) || (wait_count % 10 == 0 && flag_ProcessPauseMag == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0))
            {
              AudioController_PlayFile_Name("closelid");
            }
            if (wait_count == 2 && (flag_BleButtonPressed == 1 || RecipeInstructionSecs_Ind > 0) && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == 0)
            {
              AudioController_Stop();
              AudioController_PlayFile_Name("openlid");
            }
            if (wait_count == 2 && (flag_BleButtonPressed == 1 || RecipeInstructionSecs_Ind > 0 || RecipeInstructionSecs_Mag > 0) && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
            {
              AudioController_Stop();
              AudioController_PlayFile_Name("closelid");
            }
            if (wait_count / 10 == 6 && wait_count % 10 == 0)
            {
              if (mag_severity == 0)
              {
                float temp = 0;
                Serial.println("Enter mag _severity");
                if (struct_recipeInstructions[cur_instruction_sel_index].mag_Serevity == 1 && flag_BleButtonPressed == true && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
                {
                  Serial.println("Enter mag _severity");
                  mag_severity = 1;
                  temp = struct_recipeInstructions[cur_instruction_sel_index].Ind_makeuptime;
                  struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime += (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime * (temp / 100));
                  Serial.printf("Enter mag _severity =%d /r/n", struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime);
                  memset(data, 0, sizeof(data));
                  sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime);
                  Serial.println(data);
                  BLE_SendData(data);
                }
                else if (struct_recipeInstructions[cur_instruction_sel_index].mag_Serevity == 1 && RecipeInstructionSecs_Mag > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
                {
                  temp = struct_recipeInstructions[cur_instruction_sel_index].Ind_makeuptime;
                  Serial.println("Enter mag _severity");
                  mag_severity = 1;
                  RecipeInstructionSecs_Ind += (RecipeInstructionSecs_Mag * (temp / 100));
                  Ind_Power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
                  IndController_SetPower(Ind_Power);
                  IndController_PowerOn(1);
                  flag_ProcessPauseMag = 0;
                  RecipeInstructionSecs_Mag = 0;
                  flag_RecipeInstructionRunning_Ind = 1;
                  flag_RecipeInstructionRunning_Mag = 0;
                  flag_RecipeInstructionCompleted_Mag = 1;
                  flag_ProcessPauseMag = 0;
                  flag_PauseMagPogoPins = 0;
                  wait_time = 1;
                  warm_time = 1;
                  Display_PrintMenu(DISP_MAG, (String) "OFF");
                  RecipeInstructionSecs_Mag = 0;
                  Serial.printf("Enter mag _severity =%d /r/n", RecipeInstructionSecs_Ind);
                  memset(data, 0, sizeof(data));
                  sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
                  Serial.println(data);
                  BLE_SendData(data);
                }
              }
            }
            // FIX: guard against underflow when cur_instruction_sel_index == 0
            if (cur_instruction_sel_index > 0)
            {
              if ((struct_recipeInstructions[cur_instruction_sel_index - 1].wait_time + struct_recipeInstructions[cur_instruction_sel_index].warm_time) - struct_recipeInstructions[cur_instruction_sel_index].warm_time == RecipeInstructionSecs_Idle)
              {
                warm_time = 1;
                wait_time = 0;
                Ind_Power = 40;
                IndController_SetPower(Ind_Power);
                IndController_PowerOn(0);
                Serial.println("Enter wait_time");
              }
            }
            if (wait_count == 4)
            {
              Serial.println("induction on");
              wait_time = 1;
              warm_time = 0;
              Ind_Power = 40;
              IndController_SetPower(Ind_Power);
              IndController_PowerOn(1);
              Serial.println("induction on ");
            }
            Serial.printf("RecipeInstructionSecs_Ind2= %d %d %d %d %d \r\n", Ind_Power, RecipeInstructionSecs_Idle, wait_time, warm_time, wait_count);
            Last_RecipeInstructionSecs_Idle = RecipeInstructionSecs_Idle;
            Display_PrintTimeMin(DISP_IND, (uint32_t)RecipeInstructionSecs_Idle);
            if ((RecipeInstructionSecs_Idle == 0) && (cur_instruction_sel_index + 1 < recipeInstructions_counts) && wait_count > 4)
            {
              wait_count = 0;
              AudioController_PlayFile_Name("manual");
              Serial.printf("RecipeInstructionSecs_Ind3= %d %d \r\n", RecipeInstructionSecs_Ind, RecipeInstructionSecs_Idle);
              manual_mode = 1;
              flag_ButLongPressIndDet = 1;
              BLE_SendData("Manual Mode");
            }
            else if ((RecipeInstructionSecs_Idle == 480 || RecipeInstructionSecs_Idle == 479 || RecipeInstructionSecs_Idle == 300 || RecipeInstructionSecs_Idle == 299) && (cur_instruction_sel_index + 1 >= recipeInstructions_counts))
            {
              if (RecipeInstructionSecs_Idle == 480 || RecipeInstructionSecs_Idle == 299)
                AudioController_PlayFile_Name("recipe");
              else
                AudioController_PlayFile_Name("complete");
            }
            else if (RecipeInstructionSecs_Idle == 0)
            {
              Ind_Power = 60;
              IndController_SetPower(Ind_Power);
              flag_ButLongPressIndDet = 1;
            }
          }
        }
      }
      else
      {
        // waiting
      }
    }
    else
    {
      if ((flag_ProcessPauseMag == 1) || flag_BleButtonPressed)
      {
        if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == MagError_LID_OPEN)
        {
          static uint32_t p_data = 0;
          if ((millis() - p_data) > 20000)
          {
            p_data = millis();
            AudioController_PlayFile_Name("closelid");
          }
        }
        if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == 0)
        {
          static uint32_t p_data = 0;
          if ((millis() - p_data) > 20000)
          {
            p_data = millis();
            AudioController_PlayFile_Name("openlid");
          }
        }
      }
    }

    // For Back to idle
    if (flag_ButLongPressIndDet || flag_ButLongPressMagDet || flag_BleButLongPressIndDet)
    {
      UpdateLog(1, 1, 1, "aborted");
      UpdateRuntimeSummary(snapshot_ind_secs, snapshot_mag_secs);  // ADD
      snapshot_ind_secs = 0;                                        // ADD
      snapshot_mag_secs = 0;  
      flag_ButLongPressIndDet = 0;
      flag_ButLongPressMagDet = 0;
      flag_BleButLongPressIndDet = 0;
      cur_instruction_sel_index = 0;
      flag_RecipeInMode = 0;
      flag_DispUpdateDisable_Ind = 0;
      flag_DispUpdateDisable_Mag = 0;
      RecipeInstructionSecs_Ind = 0;
      flag_RecipeInstruction_idle = 0;
      idle = 1;
      wait_time = 1;
      warm_time = 1;
      flag_ProcessBusy = 0;
      flag_RecipeLogged = false;
      flag_LowVoltageReduced_recipe = 0;
      Ind_Power_BeforeReduce_recipe = 0;
      low_voltage_seconds_count = 0;
      low_voltage_zone = 0;
      flag_ProcessPauseMag = 0;
      flag_ProcessPauseInd = 0;
      last_low_voltage_instruction_index = -1;
      flag_IndContinuousAcrossStep = false;
      Log_execution.recipe_mode = 0;
      Log_execution.Ingredient_mode = 0;
      Log_execution.Cooking_mode = 0;
      flag_RecipeInstructionRunning_Ind = 0;
      flag_RecipeInstructionRunning_Mag = 0;
      Ind_Power = 40;
      IndController_SetPower(40);
      on2cook_para.cooking_mode = MODE_IDLE;
      IndController_PowerOn(0);
      recipePumpSplitActive = false;
      recipePumpRemainingUnits = 0;
      recipePumpInstructionIndex = -1;
      PumpOff();
      Mag_Off();
      StirrerOff();
      Display_stirrer(0);
      Display_pump(0);
      Display_purge(0);
      Display_stirrer_mag(0);
      Display_pump_mag(0);
      Display_purge_mag(0);
      Display_PrintTimeMin(DISP_MAG, 240);
      Display_PrintTimeMin(DISP_IND, 240);
      Display_PrintMenu(DISP_MAG, "Start");
      Display_PrintMenu(DISP_IND, "Start");
      Display_PrintPower(DISP_IND, 100);
      Display_PrintPower(DISP_MAG, 100);
      statMachine_Ind.transitionTo(sm_ind_idle);
      statMachine_Mag.transitionTo(sm_mag_idle);
      Display_ShowMenu();

      if (manual_mode == 0)
      {
        BLE_SendData("stop=100");
      }
      if (flag_RecipeSelfromInd || flag_RecipeSelfromMag || flag_RecipeSelfromBle)
      {
        statMachine_Ind.transitionTo(sm_ind_idle);
        statMachine_Ind.transitionTo(sm_mag_idle);
      }
      return;
    }

    // execute once
    if (flag_RecipeSelfromInd)
    {
      if (statMachine_Ind.executeOnce)
      {
        static bool Forward_once = 0;
        memset(data, 0, sizeof(data));
        sprintf(data, "INSTR=%d", cur_instruction_sel_index);
        flag_RecipeInstructionCompleted_Mag = 0;
        flag_RecipeInstructionCompleted_Ind = 0;
        Debug::printf("%s\r\n", data);
        power_count = 0;
        Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
        Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
        if (BLE_Connected == 1)
        {
          flag_ProcessBusy = 0;
          flag_ButIndDet = 1;
          flag_BleButtonPressed = 1;
        }
      }
    }
    else
    {
      if (statMachine_Mag.executeOnce)
      {
        static bool Forward_once = 0;
        memset(data, 0, sizeof(data));
        sprintf(data, "INSTR=%d", cur_instruction_sel_index);
        Debug::printf("mag=%s\r\n", data);
        power_count = 0;
        flag_RecipeInstructionCompleted_Mag = 0;
        flag_RecipeInstructionCompleted_Ind = 0;
        Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
        Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
        if (BLE_Connected == 1 && Forward_once == 0)
        {
          // reserved
        }
      }
    }

    if (statMachine_Mag.executeOnce)
    {
      AudioController_Stop();
    }
    else if (statMachine_Ind.executeOnce)
    {
      AudioController_Stop();
    }

    // recipe audio of ingredient and action only
    // NOTE: This block only manages *audio playback* (audioP = ingredient
    // name, audioI = action). It intentionally does not gate hardware
    // actuation anymore -- see the FIX below.
    if (cur_audio_index < 2)
    {
      static int count = 0;
      ++count;
      if (AudioController_IsPlaying() == false || count == 90)
      {
        count = 0;
        if (cur_audio_index == 0)
        {
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioP);
        }
        else if (cur_audio_index == 1)
        {
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioI);
        }
        flag_RecipeInstructionCompleted_Mag = 0;
        flag_RecipeInstructionCompleted_Ind = 0;
        cur_audio_index++;
      }
    }

    if (millis() - last_log_time >= 1000)
    {
      last_log_time = millis();
      if (flag_RecipeInstructionRunning_Ind || flag_RecipeInstructionRunning_Mag)
      {
        UpdateLog(1, 0, 0);
        if (flag_RecipeInstructionRunning_Ind) snapshot_ind_secs++;  // ADD
        if (flag_RecipeInstructionRunning_Mag) snapshot_mag_secs++;
        if (AudioController_IsPlaying() == false)
        {
          Ble_livelog();
        }
      }
    }

    // FIX (audio decouple): Start heating (induction/magnetron/pump)
    // immediately once the step's real start-conditions (lid state +
    // button/BLE press) are satisfied. This used to be gated behind
    // "cur_audio_index >= 2 && AudioController_IsPlaying() == false",
    // i.e. it waited for two sequential audio clips (ingredient name +
    // action) to finish playing before switching anything on. That
    // gate has been removed -- audio above now plays purely as user
    // feedback in parallel and no longer delays actuation. On a short
    // step (e.g. 20s), this recovers the several seconds that were
    // previously lost to audio playback before real heating began.
    if (true)
    {
      if (flag_ProcessBusy == 0)
      {
        if ((struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == MagError_LID_OPEN) || (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == 0) || mag_severity == 1 || struct_recipeInstructions[cur_instruction_sel_index].skip == 1)
        {
          if (flag_ButMagDet || flag_ButIndDet || flag_BleButtonPressed)
          {
            Debug::printf("recipe condition %d real %d", struct_recipeInstructions[cur_instruction_sel_index].lid_Open, Check_LimitandPogoPins());
            warm_time = 1;
            wait_time = 1;
            if (flag_BleButtonPressed)
              flag_BleButtonPressed = 0;
            if (flag_ButMagDet)
              flag_ButMagDet = 0;
            if (flag_ButIndDet)
              flag_ButIndDet = 0;

            if (AudioController_IsPlaying() == false)
            {
              Debug::println(struct_recipeInstructions[cur_instruction_sel_index].audioP);
              Debug::println("done");
            }

            flag_ProcessBusy = 1;
            if (!flag_RecipeLogged)
            {
              LogCompleteRecipe();
              flag_RecipeLogged = true;
            }
            Debug::printf("Ble Data is  INSTR_RUN=START\r\n");
            BLE_SendData("INSTR_RUN=START");

            // Stirrer
            if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == Low)
            {
              speed_stirrer = Low;
              strcpy(stir_mode, "LOW");
              BLE_SendData("STIRRER=ON,LOW");
            }
            else if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == Med)
            {
              speed_stirrer = Med;
              strcpy(stir_mode, "MED");
              BLE_SendData("STIRRER=ON,MED");
            }
            else if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == High)
            {
              speed_stirrer = High;
              strcpy(stir_mode, "HIGH");
              BLE_SendData("STIRRER=ON,HIGH");
            }
            else if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == Vhigh)
            {
              speed_stirrer = Vhigh;
              strcpy(stir_mode, "VERY_HIGH");
              BLE_SendData("STIRRER=ON,VERY_HIGH");
            }
            else
            {
              speed_stirrer = 0;
              StirrerOff();
            }

            if (struct_recipeInstructions[cur_instruction_sel_index].pumpontime > 0)
            {
              uint16_t pump_units = (uint16_t)struct_recipeInstructions[cur_instruction_sel_index].pumpontime;

              uint16_t step_total_sec = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime;

              if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > step_total_sec)
                step_total_sec = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime;

              // Default max pump spread window = 40 sec
              recipePumpWindowSec = 40;

              // If step is short, use half of the step time
              // Example: 60 sec step => pump window = 30 sec
              if (step_total_sec > 0)
              {
                uint16_t half_step_sec = step_total_sec / 2;

                if (half_step_sec < recipePumpWindowSec)
                  recipePumpWindowSec = half_step_sec;
              }

              recipePumpRemainingUnits = pump_units;
              recipePumpStartMs = millis();
              recipePumpNextMs = millis(); // first spray immediately
              recipePumpInstructionIndex = cur_instruction_sel_index;
              recipePumpSplitActive = true;

              Debug::printf("Recipe pump split started: total_units=%d, window_sec=%d\n",
                            recipePumpRemainingUnits, recipePumpWindowSec);
            }

            // Turn On Induction
            if (struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime > 0)
            {
              Ind_Power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
#ifdef DUBAI_DEVICE
              if (Ind_Power > 0)
              {
                Prev_Ind_Power = Ind_Power;
              }
#endif
              if (!flag_IndContinuousAcrossStep)
              {
                // Normal path: induction was off (or this is the first
                // step of the recipe) -- command it on fresh.
                IndController_SetPower(Ind_Power);
                IndController_PowerOn(1);
              }
              else
              {
                // FIX: induction was already left physically running by
                // the previous step's completion handling (SetPower
                // already applied there if the wattage changed, or left
                // untouched if it didn't). Do NOT call PowerOn(1) here --
                // there is nothing to turn on, and re-issuing it recreates
                // the OFF->ON edge that caused the stuck-current bug.
                // Just make sure the display matches.
                Display_PrintPower(DISP_IND, Ind_Power);
              }
              flag_IndContinuousAcrossStep = false;

              flag_RecipeInstruction_idle = 0;
              flag_RecipeInstructionCompleted_Ind = 0;
              Debug::printf("Ind Turned On\r\n");

              uint16_t ind_base_time = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime;
              RecipeInstructionSecs_Ind = flag_LowVoltageReduced_recipe
                                              ? (ind_base_time + (ind_base_time / 10))
                                              : ind_base_time;

              flag_RecipeInstructionRunning_Ind = 1;
              wait_time = 1;
            }
            else
            {
              flag_RecipeInstructionCompleted_Ind = 1;
              Debug::printf("Ind Turned Off\r\n");
              IndController_SetPower(40);
              IndController_PowerOn(0);
              flag_IndContinuousAcrossStep = false;
            }

            // Turn On Mag
            if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0)
            {
              flag_RecipeInstruction_idle = 0;
              flag_RecipeInstructionCompleted_Mag = 0;
              Debug::printf("Mag Turned On\r\n");
              if (Check_LimitandPogoPins() == MagError_LID_OPEN)
              {
                Mag_Off();
              }
              else
              {
                Mag_On();
              }
              if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
              {
                Display_PrintMenu(DISP_MAG, (String) "OFF");
                RecipeInstructionSecs_Mag = 0;
              }
              else
              {
                Mag_Power = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnPower;

                uint16_t mag_base_time = 0;
                if (flag_BleProcessTimeChanged_Mag == 1)
                {
                  mag_base_time = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime + BleProcessTimeValue_Mag;
                  flag_BleProcessTimeChanged_Mag = 0;
                }
                else
                {
                  mag_base_time = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime;
                }
                RecipeInstructionSecs_Mag = flag_LowVoltageReduced_recipe
                                                ? (mag_base_time + (mag_base_time / 10))
                                                : mag_base_time;
              }
              flag_RecipeInstructionRunning_Mag = 1;
              wait_time = 1;
            }
            else
            {
              if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
              {
                flag_RecipeInstructionRunning_Mag = 1;
                Display_PrintMenu(DISP_MAG, (String) "OFF");
              }
              if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
              {
                flag_RecipeInstructionRunning_Mag = 1;
                Display_PrintMenu(DISP_MAG, (String) "OFF");
              }
              flag_RecipeInstructionCompleted_Mag = 1;
              Debug::printf("Mag Turned Off--4\r\n");
              Mag_Off();
            }
          }
        }
        else
        {
          static uint16_t play_audio = 0;
          if (struct_recipeInstructions[cur_instruction_sel_index].warm_time == 0 && struct_recipeInstructions[cur_instruction_sel_index].wait_time == 0)
          {
            if (flag_BleButtonPressed)
            {
              // placeholder for future BLE lid checks
            }
          }
          if (RecipeInstructionSecs_Idle >= 0 && wait_count == 0 && idle == 0)
          {
            flag_RecipeInstruction_idle = 1;
            idle = 0;
            RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
          }
          if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == MagError_LID_OPEN)
          {
            if (play_audio == 0 && flag_BleButtonPressed == true)
            {
              play_audio = 1;
            }
            play_audio++;
          }
        }
      }
      else
      {
        static bool flag_PauseIndError = 0;
        static uint16_t audio_play = 0, err_cnt = 0;

        // ProcessBusy in Cooking Mode
#ifdef WAIT_TIME
        if (flag_RecipeInstructionCompleted_Ind && flag_RecipeInstructionCompleted_Mag &&
            struct_recipeInstructions[recipeInstructions_counts - 1].wait_time > 0)
        {
          Debug::printf("Instruction Completed and wait time started.\r\n");
          bool is_last_instruction = (cur_instruction_sel_index + 1 == recipeInstructions_counts);
          if (is_last_instruction)
          {
            wait_time = 1;
            int original_wait_time = struct_recipeInstructions[recipeInstructions_counts - 1].wait_time;
            int adjusted_wait_time = 0;
            if (original_wait_time > 0)
            {
              if (original_wait_time <= 3 * 60)
                adjusted_wait_time = 3 * 60;
              else if (original_wait_time <= 6 * 60)
                adjusted_wait_time = 6 * 60;
              else if (original_wait_time <= 9 * 60)
                adjusted_wait_time = 9 * 60;
              else if (original_wait_time <= 12 * 60)
                adjusted_wait_time = 12 * 60;
              else
                adjusted_wait_time = 12 * 60;

              Debug::printf("Original wait time: %d seconds, Adjusted wait time: %d seconds.\r\n",
                            original_wait_time, adjusted_wait_time);

              // FIX: Start non-blocking wait phase instead of blocking while loop
              flag_WaitPhaseActive = true;
              wait_elapsed = 0;
              wait_target = adjusted_wait_time;
              wait_last_tick = millis();
              flag_ButLongPressIndDet = 0;
              flag_ButLongPressMagDet = 0;
              flag_BleButLongPressIndDet = 0;
              return; // yield immediately, state machine handles ticks via flag_WaitPhaseActive
            }
          }
        }
#endif

#ifdef VOLTAGE_CHECK
        if ((flag_ButLongPressMagDet || flag_ButLongPressIndDet) && flag_voltageerror)
        {
          UpdateLog(1, 1, 1, "volatge error");
          flag_ButLongPressMagDet = 0;
          flag_ButLongPressIndDet = 0;
          flag_voltageerror = 0;
          StirrerOff();
          Display_stirrer(0);
          Display_pump(0);
          Display_purge(0);
          Display_stirrer_mag(0);
          Display_pump_mag(0);
          Display_purge_mag(0);
          Mag_Off();
          IndController_PowerOn(0);
          flag_RecipeInstructionCompleted_Ind = 0;
          flag_RecipeInstructionCompleted_Mag = 0;
          flag_RecipeInstructionRunning_Mag = 0;
          flag_RecipeInstructionRunning_Ind = 0;
          flag_RecipeInstruction_idle = 1;
          flag_ProcessBusy = 0;
          idle = 0;
          wait_time = 0;
          warm_time = 0;
          RecipeInstructionSecs_Idle = 0;
          wait_count = 0;
          memset(data, 0, sizeof(data));
          sprintf(data, "INSTR_RUN=COMPLETE");
          BLE_SendData(data);
          Enc_Timechg = 0;
          cur_instruction_sel_index++;
          if (cur_instruction_sel_index >= recipeInstructions_counts)
          {
            cur_instruction_sel_index = 0;
            last_cur_instruction_sel_index = 0;
            memset(data, 0, sizeof(data));
            sprintf(data, "RECIPE=COMPLETE");
            BLE_SendData(data);
            Log_execution.Cooking_mode = 0;
            Display_ShowMenu();
            if (flag_RecipeSelfromInd)
            {
              flag_RecipeInMode = 0;
              flag_DispUpdateDisable_Ind = 0;
              flag_DispUpdateDisable_Mag = 0;
              flag_RecipeInstruction_idle = 0;
              statMachine_Ind.transitionTo(sm_ind_idle);
            }
            else
            {
              flag_RecipeInMode = 0;
              flag_DispUpdateDisable_Ind = 0;
              flag_DispUpdateDisable_Mag = 0;
              flag_RecipeInstruction_idle = 0;
              statMachine_Mag.transitionTo(sm_mag_idle);
            }
          }
        }
#endif

        if (flag_RecipeInstructionCompleted_Ind && flag_RecipeInstructionCompleted_Mag)
        {
          Debug::printf("Instruction Completed\r\n");
          StirrerOff();
          Display_stirrer(0);
          Display_pump(0);
          Display_purge(0);
          Display_stirrer_mag(0);
          Display_pump_mag(0);
          Display_purge_mag(0);
          Mag_Off();

          // FIX: Do not blindly pulse induction OFF here. If the next
          // step also needs induction and there's no idle/wait/warm gap
          // between this step and the next, leave the driver physically
          // running across the boundary and only touch SetPower if the
          // target wattage actually changes. This was previously behind
          // #ifdef INDUCTION_POWER and defaulted to an unconditional
          // PowerOn(0) when that macro wasn't defined -- that unconditional
          // OFF, followed one tick later by the next step's PowerOn(1),
          // is what caused the induction driver to get stuck reporting
          // baseline current for the entire following step (see recipe
          // log: Ind_Current stayed at 1 through all of step 2 instead
          // of ramping like it did in step 1).
          bool keep_induction_on = false;
          uint16_t next_ind_power = 0;
          if ((cur_instruction_sel_index + 1) < recipeInstructions_counts)
          {
            if (struct_recipeInstructions[cur_instruction_sel_index + 1].Ind_OnTime > 0 &&
                struct_recipeInstructions[cur_instruction_sel_index].wait_time == 0 &&
                struct_recipeInstructions[cur_instruction_sel_index].warm_time == 0)
            {
              keep_induction_on = true;
              next_ind_power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index + 1].Ind_OnPower);
              Debug::printf("Keeping induction ON at next step power: %d\r\n", next_ind_power);
            }
          }

          if (keep_induction_on)
          {
            if (next_ind_power != Ind_Power)
            {
              Ind_Power = next_ind_power;
              IndController_SetPower(Ind_Power);
              Display_PrintPower(DISP_IND, Ind_Power);
              memset(data, 0, sizeof(data));
              sprintf(data, "INDPOWER=%d", Ind_Power);
              BLE_SendData(data);
              Debug::printf("Induction power changed across step boundary to %d\r\n", Ind_Power);
            }
            else
            {
              Debug::printf("Induction power unchanged across step boundary, left running at %d\r\n", Ind_Power);
            }
            // Do NOT call IndController_PowerOn() here in either branch --
            // the driver is already energized and stays that way.
            flag_IndContinuousAcrossStep = true;
          }
          else
          {
            IndController_PowerOn(0);
            flag_IndContinuousAcrossStep = false;
          }

          flag_RecipeInstructionCompleted_Ind = 0;
          flag_RecipeInstructionCompleted_Mag = 0;
          flag_RecipeInstructionRunning_Mag = 0;
          flag_RecipeInstructionRunning_Ind = 0;
          flag_RecipeInstruction_idle = 1;
          flag_ProcessBusy = 0;
          idle = 0;
          wait_time = 0;
          warm_time = 0;
          RecipeInstructionSecs_Idle = 0;
          wait_count = 0;
          memset(data, 0, sizeof(data));
          sprintf(data, "INSTR_RUN=COMPLETE");
          Debug::printf("Ble Data is %s\r\n", data);
          BLE_SendData(data);
          Enc_Timechg = 0;
          cur_instruction_sel_index++;
          if (cur_instruction_sel_index >= recipeInstructions_counts)
          {
            UpdateLog(1, 1, 1, "completed");
            UpdateRuntimeSummary(snapshot_ind_secs, snapshot_mag_secs);  
            snapshot_ind_secs = 0;                                        
            snapshot_mag_secs = 0; 
            cur_instruction_sel_index = 0;
            last_cur_instruction_sel_index = 0;
            memset(data, 0, sizeof(data));
            sprintf(data, "RECIPE=COMPLETE");
            Debug::printf("Ble Data is IND %s\r\n", data);
            BLE_SendData(data);
            Log_execution.Cooking_mode = 0;
            flag_RecipeLogged = false;
            Display_ShowMenu();
            if (AudioController_IsPlaying() == false)
            {
              AudioController_PlayFile_Name("Recipe_competed");
            }
            if (flag_RecipeSelfromInd)
            {
              flag_RecipeInMode = 0;
              flag_DispUpdateDisable_Ind = 0;
              flag_DispUpdateDisable_Mag = 0;
              flag_RecipeInstruction_idle = 0;
              Display_PrintMenu(DISP_MAG, "START");
              statMachine_Ind.transitionTo(sm_ind_idle);
              statMachine_Mag.transitionTo(sm_mag_idle);
            }
            else
            {
              flag_RecipeInMode = 0;
              flag_DispUpdateDisable_Ind = 0;
              flag_DispUpdateDisable_Mag = 0;
              flag_RecipeInstruction_idle = 0;
              Display_PrintMenu(DISP_MAG, "START");
              statMachine_Mag.transitionTo(sm_mag_idle);
              statMachine_Ind.transitionTo(sm_ind_idle);
            }
          }
        }

        if (flag_RecipeInstructionRunning_Ind && flag_RecipeInstructionCompleted_Ind)
        {
          if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
          {
            Debug::printf("Ind Turned Off--0\r\n");
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionCompleted_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
            IndController_PowerOn(0);
            StirrerOff();
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            Debug::printf("Ind Turned Off--1\r\n");
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
            flag_RecipeInstructionCompleted_Ind = 1;
            flag_RecipeInstructionCompleted_Mag = 1;
            IndController_PowerOn(0);
          }
          else
          {
            Debug::printf("Ind Turned Off--2\r\n");
            flag_RecipeInstructionRunning_Ind = 0;
            IndController_PowerOn(0);
            AudioController_PlayFile_Name("I Stopped");
            Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
          }
        }

        if (flag_RecipeInstructionRunning_Mag && flag_RecipeInstructionCompleted_Mag)
        {
          if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
          {
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && RecipeInstructionSecs_Ind > 0)
          {
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else
          {
            Debug::printf("Mag Turned Off\r\n");
            Mag_Off();
            if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
              AudioController_PlayFile_Name("M_Stopped");
            flag_RecipeInstructionRunning_Mag = 0;
          }
        }

        //********************Pause and Error Detection START**************
        if ((flag_ProcessPauseMag == 0) && (flag_RecipeInstructionRunning_Mag))
        {
#ifdef VOLTAGE_CHECK

  // ─────────────────────────────────────────────
  // HIGH VOLTAGE HARD STOP
  // ─────────────────────────────────────────────
  if (on2cook_para.Induction_voltage > 255)
  {
    Debug::println("Induction Voltage exceeded limit. Stopping.");

    Display_PrintError(DISP_MAG, "Voltage High");
    Display_PrintError(DISP_IND, "Voltage High");

    BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");

    Mag_Off();
    IndController_PowerOn(0);

    flag_RecipeInstructionRunning_Mag = 0;
    flag_RecipeInstructionRunning_Ind = 0;

    flag_LowVoltageReduced_recipe = 0;
    Ind_Power_BeforeReduce_recipe = 0;

    low_voltage_seconds_count = 0;
    low_voltage_zone = 0;
    low_voltage_timer_added_level = 0;
    last_low_voltage_instruction_index = -1;
  }

  // ─────────────────────────────────────────────
  // CURRENT STEP RESET
  // This is the ONLY place where timer compensation latch resets.
  // If recipe moves to next instruction, allow timer correction again.
  // ─────────────────────────────────────────────
  if (last_low_voltage_instruction_index != cur_instruction_sel_index)
  {
    low_voltage_timer_added_level = 0;
    last_low_voltage_instruction_index = cur_instruction_sel_index;

    flag_LowVoltageReduced_recipe = 0;
    Ind_Power_BeforeReduce_recipe = 0;
    low_voltage_zone = 0;
    low_voltage_seconds_count = 0;
  }

  // ─────────────────────────────────────────────
  // ZONE 1: 202V to 212V
  // Cap induction to max 80%.
  // Add timer +10% once for this recipe step.
  // ─────────────────────────────────────────────
  if (flag_RecipeInstructionRunning_Ind &&
      on2cook_para.Induction_voltage <= 212 &&
      on2cook_para.Induction_voltage > 202)
  {
    if (!flag_LowVoltageReduced_recipe)
    {
      Ind_Power_BeforeReduce_recipe = Ind_Power;

      flag_LowVoltageReduced_recipe = 1;
      low_voltage_zone = 1;
      low_voltage_seconds_count = 0;
      last_voltage_second_tick = millis();
    }

    // Power cap logic:
    // Only reduce if captured/original recipe power is above 80.
    // Never increase power if it is already below 80.
    if (Ind_Power_BeforeReduce_recipe > 80)
    {
      Ind_Power = 80;
    }
    else
    {
      Ind_Power = Ind_Power_BeforeReduce_recipe;
    }

    IndController_SetPower(Ind_Power);
    Display_PrintPower(DISP_IND, Ind_Power);

    memset(data, 0, sizeof(data));
    sprintf(data, "INDPOWER=%d", Ind_Power);
    BLE_SendData(data);

    // Timer compensation:
    // Add +10% only once for this recipe step.
    if (low_voltage_timer_added_level < 1)
    {
      if (RecipeInstructionSecs_Ind > 0)
      {
        RecipeInstructionSecs_Ind += (RecipeInstructionSecs_Ind / 10); // +10%
        Display_PrintTimeMin(DISP_IND, RecipeInstructionSecs_Ind);
      }

      if (RecipeInstructionSecs_Mag > 0)
      {
        RecipeInstructionSecs_Mag += (RecipeInstructionSecs_Mag / 10); // +10%
        Display_PrintTimeMin(DISP_MAG, RecipeInstructionSecs_Mag);
      }

      low_voltage_timer_added_level = 1;

      Debug::println("Recipe: Zone 1 low voltage - timer +10% added once for this step");
      UpdateLog(1, 0, 0, "voltage zone 1 - timer +10% added once for this step");
    }

    low_voltage_zone = 1;
  }

  // ─────────────────────────────────────────────
  // ZONE 2: 180V to 202V
  // Cap induction to max 70%.
  // Timer total required = +20% for this recipe step.
  // If Zone 1 already added +10%, add only extra +10%.
  // ─────────────────────────────────────────────
  else if (flag_RecipeInstructionRunning_Ind &&
           on2cook_para.Induction_voltage <= 202 &&
           on2cook_para.Induction_voltage >= 180)
  {
    if (!flag_LowVoltageReduced_recipe)
    {
      Ind_Power_BeforeReduce_recipe = Ind_Power;

      flag_LowVoltageReduced_recipe = 1;
      low_voltage_zone = 2;
      low_voltage_seconds_count = 0;
      last_voltage_second_tick = millis();
    }

    // Power cap logic:
    // Only reduce if captured/original recipe power is above 70.
    // Never increase power if it is already below 70.
    if (Ind_Power_BeforeReduce_recipe > 70)
    {
      Ind_Power = 70;
    }
    else
    {
      Ind_Power = Ind_Power_BeforeReduce_recipe;
    }

    IndController_SetPower(Ind_Power);
    Display_PrintPower(DISP_IND, Ind_Power);

    memset(data, 0, sizeof(data));
    sprintf(data, "INDPOWER=%d", Ind_Power);
    BLE_SendData(data);

    if (low_voltage_timer_added_level == 0)
    {
      // Directly entered Zone 2 from normal voltage.
      // Add full +20%.
      if (RecipeInstructionSecs_Ind > 0)
      {
        RecipeInstructionSecs_Ind += (RecipeInstructionSecs_Ind / 5); // +20%
        Display_PrintTimeMin(DISP_IND, RecipeInstructionSecs_Ind);
      }

      if (RecipeInstructionSecs_Mag > 0)
      {
        RecipeInstructionSecs_Mag += (RecipeInstructionSecs_Mag / 5); // +20%
        Display_PrintTimeMin(DISP_MAG, RecipeInstructionSecs_Mag);
      }

      low_voltage_timer_added_level = 2;

      Debug::println("Recipe: Zone 2 low voltage - timer +20% added once for this step");
      UpdateLog(1, 0, 0, "voltage zone 2 - timer +20% added once for this step");
    }
    else if (low_voltage_timer_added_level == 1)
    {
      // Zone 1 already added +10%.
      // Now voltage dropped further to Zone 2, so add only extra +10%.
      if (RecipeInstructionSecs_Ind > 0)
      {
        RecipeInstructionSecs_Ind += (RecipeInstructionSecs_Ind / 10); // extra +10%
        Display_PrintTimeMin(DISP_IND, RecipeInstructionSecs_Ind);
      }

      if (RecipeInstructionSecs_Mag > 0)
      {
        RecipeInstructionSecs_Mag += (RecipeInstructionSecs_Mag / 10); // extra +10%
        Display_PrintTimeMin(DISP_MAG, RecipeInstructionSecs_Mag);
      }

      low_voltage_timer_added_level = 2;

      Debug::println("Recipe: Zone 1 to Zone 2 - extra timer +10% added once for this step");
      UpdateLog(1, 0, 0, "voltage zone 1 to zone 2 - extra timer +10% added once for this step");
    }

    low_voltage_zone = 2;
  }

  // ─────────────────────────────────────────────
  // NORMAL / OTHER VOLTAGE RANGE
  // Do not reset timer latch here.
  // This prevents 230 → 200 → 225 → 200 from adding time again.
  // Actual power restore happens only above 225V below.
  // ─────────────────────────────────────────────
  else
  {
    low_voltage_seconds_count = 0;
    last_voltage_second_tick = millis();
  }

  // ─────────────────────────────────────────────
  // VOLTAGE RESTORED ABOVE 225V
  // Restore original recipe induction power.
  //
  // IMPORTANT:
  // Do NOT reset low_voltage_timer_added_level here.
  // Do NOT reset last_low_voltage_instruction_index here.
  //
  // Timer compensation must remain locked for this recipe step.
  // It resets only when cur_instruction_sel_index changes.
  // ─────────────────────────────────────────────
  if (flag_RecipeInstructionRunning_Ind &&
      flag_LowVoltageReduced_recipe &&
      on2cook_para.Induction_voltage > 225)
  {
    flag_LowVoltageReduced_recipe = 0;

    low_voltage_zone = 0;
    low_voltage_seconds_count = 0;

    // Do NOT do this here:
    // low_voltage_timer_added_level = 0;
    // last_low_voltage_instruction_index = -1;

    if (Ind_Power_BeforeReduce_recipe > 0)
    {
      Ind_Power = Ind_Power_BeforeReduce_recipe;
      Ind_Power_BeforeReduce_recipe = 0;

      IndController_SetPower(Ind_Power);
      Display_PrintPower(DISP_IND, Ind_Power);

      memset(data, 0, sizeof(data));
      sprintf(data, "INDPOWER=%d", Ind_Power);
      BLE_SendData(data);
    }

    Display_PrintMenu(DISP_IND, "Start");

    if (flag_RecipeInstructionRunning_Mag)
    {
      Mag_Power = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnPower;

      Mag_On();
      Display_PrintPower(DISP_MAG, Mag_Power);

      memset(data, 0, sizeof(data));
      sprintf(data, "MAGPOWER=%d", Mag_Power);
      BLE_SendData(data);

      Display_PrintMenu(DISP_MAG, "Start");
    }
  }

  // ─────────────────────────────────────────────
  // CRITICAL LOW VOLTAGE HARD STOP
  // Below 180V
  // ─────────────────────────────────────────────
  if (on2cook_para.Induction_voltage < 180 &&
      on2cook_para.Induction_voltage > 10)
  {
    Debug::println("Induction Voltage critically low. Stopping.");

    Display_PrintError(DISP_MAG, "Voltage Low");
    Display_PrintError(DISP_IND, "Voltage Low");

    BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");

    Mag_Off();
    IndController_PowerOn(0);

    flag_voltageerror = 1;

    flag_RecipeInstructionRunning_Mag = 0;
    flag_RecipeInstructionRunning_Ind = 0;

    flag_LowVoltageReduced_recipe = 0;
    Ind_Power_BeforeReduce_recipe = 0;

    low_voltage_seconds_count = 0;
    low_voltage_zone = 0;
    low_voltage_timer_added_level = 0;
    last_low_voltage_instruction_index = -1;
  }

#endif

          if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            // lid open as expected, no action needed
          }
          else if (Check_LimitandPogoPins() == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            Debug::println("check mag open case");
            flag_ProcessPauseMag = 1;
            flag_PauseMagPogoPins = 1;
            idle = 0;
            wait_time = 0;
            warm_time = 0;
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            AudioController_PlayFile_Name("openlid");
          }
          else if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
          {
            if (Check_LimitandPogoPins() == MagError_LID_OPEN)
            {
              UpdateLog(1, 0, 0, "Lid open");
              Debug::println("check mag close");
                Mag_Off();
                Ind_Power = 0;
                IndController_SetPower(Ind_Power);
                IndController_PowerOn(0);
                flag_IndContinuousAcrossStep = false;
                if (flag_PumpOn || flag_PurgeOn)
                {
                  PumpOff();
                  flag_PurgeOn = 0;
                  Display_pump(0);
                  Display_pump_mag(0);
                  Display_purge(0);
                  Display_purge_mag(0);
                  BLE_SendData("PUMP=OFF");
                }
                Display_PrintError(DISP_MAG, "Lid open");
                Display_PrintError(DISP_IND, "Lid open");
                flag_ProcessPauseMag = 1;
                flag_PauseMagPogoPins = 1;
                idle = 0;
                wait_time = 0;
                warm_time = 0;
                flag_RecipeInstructionRunning_Mag = 0;
                flag_RecipeInstructionRunning_Ind = 0;
                BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
                AudioController_PlayFile_Name("check_food");
              }
            
          }

          // User Pause Detection
          if (flag_ButMagDet || flag_BleMagPause)
          {
            memset(data, 0, sizeof(data));
            strcpy(data, "MAG=PAUSE");
            BLE_SendData(data);
            flag_ButMagDet = 0;
            flag_BleMagPause = 0;
            Mag_Off();
            AudioController_PlayFile_Name("M Paused");
            flag_RecipeInstructionRunning_Mag = 0;
            Debug::printf("Mag Turned Off--2\r\n");
            Display_PrintMenu(DISP_MAG, "PAUSE");
            flag_ProcessPauseMag = 1;
            flag_PauseMagUser = 1;
            idle = 0;
            wait_time = 0;
            warm_time = 0;
          }
        }

        if (flag_ProcessPauseMag)
        {
          if (flag_PauseMagPogoPins)
          {
            if (mag_severity == 0)
            {
              if (Check_LimitandPogoPins() == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
              {
                Debug::println("check mag close");
                BLE_SendData("MAG_RUN=START,IND_RUN=START,");
                flag_ProcessPauseMag = 0;
                flag_PauseMagPogoPins = 0;
                flag_RecipeInstructionRunning_Mag = 1;
                flag_RecipeInstructionRunning_Ind = 1;
                wait_time = 1;
                warm_time = 1;
                Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
                if (RecipeInstructionSecs_Mag > 0)
                {
                  Mag_On();
                }
                if (RecipeInstructionSecs_Mag == 0)
                {
                  Display_PrintTimeMin(DISP_MAG, (uint32_t)0);
                }
                Ind_Power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
                IndController_SetPower(Ind_Power);
                IndController_PowerOn(1);
              }
              else if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
              {
                Debug::println("check mag open");
                BLE_SendData("MAG_RUN=START,IND_RUN=START,");
                flag_ProcessPauseMag = 0;
                flag_PauseMagPogoPins = 0;
                flag_RecipeInstructionRunning_Mag = 1;
                flag_RecipeInstructionRunning_Ind = 1;
                wait_time = 1;
                warm_time = 1;
                Ind_Power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
                IndController_SetPower(Ind_Power);
                IndController_PowerOn(1);
              }
              else if (Check_LimitandPogoPins() == 0)
              {
                // reserved for future handling
              }
            }
          }
          else if (flag_PauseMagUser)
          {
            if (flag_ButMagDet || flag_BleMagStart)
            {
              memset(data, 0, sizeof(data));
              strcpy(data, "MAG=START");
              BLE_SendData(data);
              flag_BleMagStart = 0;
              flag_ButMagDet = 0;
              flag_ProcessPauseMag = 0;
              flag_RecipeInstructionRunning_Mag = 1;
              flag_PauseMagUser = 0;
              Mag_On();
              AudioController_PlayFile_Name("M Started");
            }
          }
        }

        if ((flag_ProcessPauseInd == 0) && (flag_RecipeInstructionRunning_Ind))
        {
          static bool err_flag = 0;
          uint8_t error = 0;
          char e[30];
          memset(e, 0, sizeof(e));

          if (on2cook_para.Induction_voltage > 255)
          {
            Debug::println("Pan removed or Induction Voltage exceeded limit. Stopping.");
            Display_PrintError(DISP_MAG, "Voltage High");
            Display_PrintError(DISP_IND, "Voltage High");
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            Mag_Off();
            IndController_PowerOn(0);
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
          }
          if (on2cook_para.Induction_voltage < 180 && on2cook_para.Induction_voltage > 10)
          {
            Debug::println("Pan removed or Induction Voltage below 180. Stopping.");
            Display_PrintError(DISP_MAG, "Voltage Low");
            Display_PrintError(DISP_IND, "Voltage Low");
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            Mag_Off();
            IndController_PowerOn(0);
            flag_voltageerror = 1;
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
          }
          if (IndController_CheckNoPan() == 1)
          {
            error = IndController_CheckNoPan();
            Mag_Off();
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            UpdateLog(1, 0, 0, e);
            sprintf(e, "No Pan");
            Display_PrintError(DISP_IND, e);
            AudioController_PlayFile_Name("I Paused");
            flag_ProcessPauseInd = 1;
            flag_PauseIndError = 1;
            flag_RecipeInstructionRunning_Ind = 0;
            flag_RecipeInstructionRunning_Mag = 0;
          }
          if (IndController_ReadError() != 0 && IndController_ReadError() != 10)
          {
            audio_play = 0;
            err_cnt = 0;
            Mag_Off();
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            flag_PauseIndError = 1;
            error = IndController_ReadError();

            if (error == 2)
              sprintf(e, "Circuit failure");
            else if (error == 3)
              sprintf(e, "IGBT over temperature");
            else if (error == 4)
              sprintf(e, "IGBT Sensor Failure");
            else if (error == 5)
              sprintf(e, "Oversurface overheated");
            else if (error == 6)
              sprintf(e, "surface sensor failure");
            else if (error == 7)
              sprintf(e, "overcurrent");
            else if (error == 8)
              sprintf(e, "overvoltage");
            else if (error == 10)
              sprintf(e, "communication failed");

            Display_PrintError(DISP_IND, e);
            Debug::printf("Induction Error %d\r\n", error);
            memset(data, 0, sizeof(data));
            sprintf(data, "Error=%s", e);
            BLE_SendData(data);
            IndController_PowerOn(0);
            AudioController_PlayFile_Name("I Paused");
            flag_ProcessPauseInd = 1;
            flag_PauseIndError = 1;
            flag_RecipeInstructionRunning_Ind = 0;
            flag_RecipeInstructionRunning_Mag = 0;
            struct timeval tv;
            gettimeofday(&tv, NULL);
            if ((tv.tv_sec - time_sec) < 120 && err_no == error && errgen == 1)
              errcount = errcount + 1;
            else
              errcount = 1;
            err_cnt = 0;
            err_flag = 0;
          }
          if (flag_ButIndDet || flag_BleIndPause)
          {
            idle = 0;
            wait_time = 0;
            warm_time = 0;
            memset(data, 0, sizeof(data));
            strcpy(data, "IND=PAUSE");
            BLE_SendData(data);
            IndController_PowerOn(0);
            AudioController_PlayFile_Name("I Paused");
            flag_BleIndPause = 0;
            flag_ButIndDet = 0;
            flag_RecipeInstructionRunning_Ind = 0;
            Display_PrintMenu(DISP_IND, "PAUSE");
            flag_ProcessPauseInd = 1;
            flag_PauseIndUser = 1;
          }
        }

        if (flag_ProcessPauseInd)
        {
          if (flag_PauseIndError)
          {
            if (IndController_ReadError() == 0 && IndController_CheckNoPan() == 0)
            {
              audio_play = 0;
              err_cnt = 0;
              flag_ProcessPauseInd = 0;
              flag_PauseIndError = 0;
              Mag_On();
              Ind_Power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
              IndController_SetPower(Ind_Power);
              IndController_PowerOn(1);
              flag_RecipeInstructionRunning_Ind = 1;
              flag_RecipeInstructionRunning_Mag = 1;
              Nvs_Errcountupdate(0, 1, 0);
            }
            else
            {
              uint8_t err = IndController_ReadError();
              if (errcount <= 4)
              {
                if (audio_play == 0 || audio_play == 500 || audio_play == 700)
                {
                  char err_audio[20];
                  memset(err_audio, 0, sizeof(err_audio));
                  sprintf(err_audio, "E%d", err);
                  if (audio_play <= 500)
                    AudioController_PlayFile_Name(err_audio);
                  if (audio_play >= 700 && err_cnt >= 5)
                  {
                    AudioController_PlayFile_Name("restart");
                    audio_play = 0;
                    err_cnt = 5;
                  }
                  err_cnt++;
                  if (err_cnt < 5)
                    audio_play = 0;
                  Nvs_Errcountupdate(err, errcount, 1);
                }
                audio_play++;
              }
              else
              {
                if (err_cnt == 0)
                  Display_PrintMenu(DISP_IND, "Contact to Support");
                if (audio_play == 0 || audio_play == 500 || audio_play == 700)
                {
                  char err_audio[20];
                  memset(err_audio, 0, sizeof(err_audio));
                  sprintf(err_audio, "E%d", err);
                  if (audio_play <= 500)
                    AudioController_PlayFile_Name(err_audio);
                  if (audio_play >= 700 && err_cnt >= 5)
                  {
                    AudioController_PlayFile_Name("contact");
                    audio_play = 0;
                    err_cnt = 5;
                  }
                  if (err_cnt < 5)
                    audio_play = 0;
                  err_cnt++;
                  Nvs_Errcountupdate(err, errcount, 1);
                }
                audio_play++;
              }
            }
          }
          if (flag_PauseIndUser)
          {
            if (flag_ButIndDet || flag_BleIndStart)
            {
              memset(data, 0, sizeof(data));
              strcpy(data, "IND=START");
              BLE_SendData(data);
              IndController_PowerOn(1);
              AudioController_PlayFile_Name("I Start");
              flag_BleIndStart = 0;
              flag_ButIndDet = 0;
              flag_ProcessPauseInd = 0;
              flag_RecipeInstructionRunning_Ind = 1;
              flag_PauseIndUser = 0;
            }
          }
        }

        //********************Pause and Error Detection END**************

        ///////// stirrer and pump detection/////////////////////////
        if (flag_ButDoublePressIndDet)
        {
          flag_ButDoublePressIndDet = 0;
          flag_StirrerPumpScreenActive_ind = !(flag_StirrerPumpScreenActive_ind);
          if (flag_StirrerPumpScreenActive_ind == 1)
            Display_PrintMenu(DISP_IND, "STIRRER");
        }
        if (flag_ButDoublePressMagDet)
        {
          flag_ButDoublePressMagDet = 0;
          flag_StirrerPumpScreenActive_mag = !(flag_StirrerPumpScreenActive_mag);
          if (flag_StirrerPumpScreenActive_mag == 1)
            Display_PrintMenu(DISP_MAG, "STIRRER");
        }

        if (flag_StirrerPumpScreenActive_ind)
        {
          if ((flag_ButIndDet || flag_BleButtonPressed) && flagstirrer == 0 && flagpump == 0)
          {
            flag_ButIndDet = 0;
            flag_BleButtonPressed = 0;
            if (index_StirrerPumpScreen == 0)
            {
              Debug::println("Stirrer Start");
              flagstirrer = 1;
              Display_PrintMenu(DISP_IND, "OFF");
            }
            else if (index_StirrerPumpScreen == 1)
            {
              flagpump = 1;
              Display_PrintTimeMin(DISP_IND, PumpRunSecs);
            }
          }
          else if ((flag_ButIndDet || flag_BleButtonPressed) && flagstirrer)
          {
            Display_PrintMenu(DISP_IND, "STIRRER");
            Debug::printf("mode selected=%d \n", stirrer_enc);
            if (stirrer_enc >= -4)
            {
              if (stirrer_enc == 1 || stirrer_enc == -1)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Low;
              }
              else if (stirrer_enc == 2 || stirrer_enc == -2)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Med;
              }
              else if (stirrer_enc == 3 || stirrer_enc == -3)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = High;
              }
              else if (stirrer_enc == 4 || stirrer_enc == -4)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Vhigh;
              }
              Debug::printf("speed=%d \n", speed_stirrer);
              Debug::println("1111111111111");
              StirrerOn();
            }
            if (stirrer_enc == 0)
            {
              Debug::println("off");
              StirrerOff();
            }
            flagstirrer = 0;
            flag_ButIndDet = 0;
            flag_BleButtonPressed = 0;
            stirrer_enc = 0;
          }
          else if ((flag_ButIndDet || flag_BleButtonPressed) && flagpump)
          {
            flag_PumpOn = 1;
            Display_PrintMenu(DISP_IND, "Pump");
            Debug::printf("Pump run sec =%d\n", PumpRunSecs);
          }
          if (flagpump)
            Display_PrintTimeMin(DISP_IND, PumpRunSecs);

          if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
          {
            if (flagstirrer == 0 && flagpump == 0)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
              {
                if (index_StirrerPumpScreen < 1)
                  index_StirrerPumpScreen++;
              }
              else
              {
                if (index_StirrerPumpScreen > 0)
                  index_StirrerPumpScreen--;
              }
              if (index_StirrerPumpScreen == 0)
                Display_PrintMenu(DISP_IND, "STIRRER");
              else if (index_StirrerPumpScreen == 1)
                Display_PrintMenu(DISP_IND, "PUMP");
            }
            else if (flagstirrer == 1)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
              {
                if (stirrer_enc < 4)
                  stirrer_enc++;
              }
              else
              {
                if (stirrer_enc > -4)
                  stirrer_enc--;
              }
              if (stirrer_enc == 0)
              {
                Display_PrintMenu(DISP_IND, "OFF");
                strcpy(stir_mode, "OFF");
              }
              else if (stirrer_enc == 1 || stirrer_enc == -1)
                Display_PrintMenu(DISP_IND, "Low");
              else if (stirrer_enc == 2 || stirrer_enc == -2)
                Display_PrintMenu(DISP_IND, "Med");
              else if (stirrer_enc == 3 || stirrer_enc == -3)
                Display_PrintMenu(DISP_IND, "High");
              else if (stirrer_enc == 4 || stirrer_enc == -4)
                Display_PrintMenu(DISP_IND, "Very High");
            }
            else if (flagpump)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
                PumpRunSecs++;
              else if (PumpRunSecs > 0)
                PumpRunSecs--;
              Display_PrintTimeMin(DISP_IND, PumpRunSecs);
            }
          }
        }
        else if (flag_StirrerPumpScreenActive_mag == 1)
        {
          if ((flag_ButMagDet || flag_BleButtonPressed) && flagstirrer == 0 && flagpump == 0)
          {
            flag_ButMagDet = 0;
            flag_BleButtonPressed = 0;
            if (index_StirrerPumpScreen == 0)
            {
              Debug::println("Stirrer Start");
              flagstirrer = 1;
              Display_PrintMenu(DISP_MAG, stir_mode);
            }
            else if (index_StirrerPumpScreen == 1)
            {
              flagpump = 1;
              Display_PrintTimeMin(DISP_MAG, PumpRunSecs);
            }
          }
          else if ((flag_ButMagDet || flag_BleButtonPressed) && flagstirrer)
          {
            Display_PrintMenu(DISP_MAG, "STIRRER");
            Debug::printf("mode selected=%d \n", stirrer_enc);
            if (stirrer_enc >= -4)
            {
              if (stirrer_enc == 1 || stirrer_enc == -1)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Low;
              }
              else if (stirrer_enc == 2 || stirrer_enc == -2)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Med;
              }
              else if (stirrer_enc == 3 || stirrer_enc == -3)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = High;
              }
              else if (stirrer_enc == 4 || stirrer_enc == -4)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Vhigh;
              }
              Debug::printf("speed=%d \n", speed_stirrer);
              Debug::println("2222222222");
              StirrerOn();
            }
            if (stirrer_enc == 0)
            {
              Debug::println("off");
              StirrerOff();
            }
            flagstirrer = 0;
            flag_ButMagDet = 0;
            flag_BleButtonPressed = 0;
            stirrer_enc = 0;
          }
          else if ((flag_ButMagDet || flag_BleButtonPressed) && flagpump)
          {
            flag_PumpOn = 1;
            Display_PrintMenu(DISP_MAG, "Pump");
            Debug::printf("Pump run sec =%d\n", PumpRunSecs);
          }
          if (flagpump)
            Display_PrintTimeMin(DISP_MAG, PumpRunSecs);

          if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
          {
            if (flagstirrer == 0 && flagpump == 0)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
              {
                if (index_StirrerPumpScreen < 1)
                  index_StirrerPumpScreen++;
              }
              else
              {
                if (index_StirrerPumpScreen > 0)
                  index_StirrerPumpScreen--;
              }
              if (index_StirrerPumpScreen == 0)
                Display_PrintMenu(DISP_MAG, "STIRRER");
              else if (index_StirrerPumpScreen == 1)
                Display_PrintMenu(DISP_MAG, "PUMP");
            }
            else if (flagstirrer == 1)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
              {
                if (stirrer_enc < 4)
                  stirrer_enc++;
              }
              else
              {
                if (stirrer_enc > -4)
                  stirrer_enc--;
              }
              if (stirrer_enc == 0)
                Display_PrintMenu(DISP_MAG, "OFF");
              else if (stirrer_enc == 1 || stirrer_enc == -1)
                Display_PrintMenu(DISP_MAG, "Low");
              else if (stirrer_enc == 2 || stirrer_enc == -2)
                Display_PrintMenu(DISP_MAG, "Med");
              else if (stirrer_enc == 3 || stirrer_enc == -3)
                Display_PrintMenu(DISP_MAG, "High");
              else if (stirrer_enc == 4 || stirrer_enc == -4)
                Display_PrintMenu(DISP_MAG, "Very High");
            }
            else if (flagpump)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
                PumpRunSecs++;
              else if (PumpRunSecs > 0)
                PumpRunSecs--;
              Display_PrintTimeMin(DISP_MAG, PumpRunSecs);
            }
            LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
          }
        }
        else
        {
          // Encoder changes for Mag timer adjustment
          if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG) && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == 0)
          {
            static uint32_t data_in_pos = 0, data_in_neg = 0;
            if (flag_RecipeInstructionRunning_Mag == 1 && flag_ProcessPauseMag == 0 && RecipeInstructionSecs_Mag != 0)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
              {
                if (RecipeInstructionSecs_Mag > 10)
                {
                  Enc_Timechg = 1;
                  Enc_count = 0;
                  if (millis() - data_in_neg > 500)
                    enc_fastnegmag = 0;
                  if (enc_fastnegmag == 0)
                    data_in_neg = millis();
                  enc_fastnegmag++;
                  if (enc_fastnegmag > 2)
                  {
                    if (RecipeInstructionSecs_Mag > 70)
                      RecipeInstructionSecs_Mag -= 70;
                    else if (RecipeInstructionSecs_Mag > 10)
                      RecipeInstructionSecs_Mag -= 10;
                    enc_fastnegmag = 0;
                  }
                  else
                    RecipeInstructionSecs_Mag -= 10;
                  if (flag_RecipeInstruction_idle == 1)
                    RecipeInstructionSecs_Idle -= 10;
                }
              }
              else
              {
                Enc_Timechg = 1;
                Enc_count = 0;
                if (millis() - data_in_pos > 500)
                  enc_fastposmag = 0;
                if (enc_fastposmag == 0)
                  data_in_pos = millis();
                enc_fastposmag++;
                if (enc_fastposmag > 2)
                {
                  RecipeInstructionSecs_Mag += 70;
                  enc_fastposmag = 0;
                }
                else
                  RecipeInstructionSecs_Mag += 10;
              }
            }
            LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
          }

          // Encoder changes for Ind timer adjustment
          if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
          {
            static uint32_t data_in_pos = 0, data_in_neg = 0;
            if (flag_RecipeInstructionRunning_Ind == 1 && flag_ProcessPauseMag == 0 && RecipeInstructionSecs_Ind != 0)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
              {
                if (RecipeInstructionSecs_Ind > 10)
                {
                  Enc_Timechg = 1;
                  Enc_count = 0;
                  if (millis() - data_in_neg > 500)
                    enc_fastnegind = 0;
                  if (enc_fastnegind == 0)
                    data_in_neg = millis();
                  enc_fastnegind++;
                  if (enc_fastnegind > 2)
                  {
                    if (RecipeInstructionSecs_Ind > 70)
                      RecipeInstructionSecs_Ind -= 70;
                    else if (RecipeInstructionSecs_Ind > 10)
                      RecipeInstructionSecs_Ind -= 10;
                    enc_fastnegind = 0;
                  }
                  else
                    RecipeInstructionSecs_Ind -= 10;
                  if (flag_RecipeInstruction_idle == 1)
                    RecipeInstructionSecs_Idle -= 10;
                }
              }
              else
              {
                Enc_Timechg = 1;
                Enc_count = 0;
                if (millis() - data_in_pos > 500)
                  enc_fastposind = 0;
                if (enc_fastposind == 0)
                  data_in_pos = millis();
                enc_fastposind++;
                if (enc_fastposind > 2)
                {
                  RecipeInstructionSecs_Ind += 70;
                  enc_fastposind = 0;
                }
                else
                  RecipeInstructionSecs_Ind += 10;
              }
            }
            LastEncVal_Ind = Read_EncoderVal(ENC_IND);
          }
        }

        if (flag_BleProcessTimeChanged_Ind)
        {
          flag_BleProcessTimeChanged_Ind = 0;
          RecipeInstructionSecs_Ind = BleProcessTimeValue_Ind;
          memset(data, 0, sizeof(data));
          sprintf(data, "INDPROCESSTIME=%d", RecipeInstructionSecs_Ind);
          BLE_SendData(data);
        }

        if (flag_BleProcessTimeChanged_Mag)
        {
          flag_BleProcessTimeChanged_Mag = 0;
          RecipeInstructionSecs_Mag += BleProcessTimeValue_Mag;
          memset(data, 0, sizeof(data));
          sprintf(data, "MAGPROCESSTIME=%d", RecipeInstructionSecs_Mag);
          BLE_SendData(data);
        }
      }
    }

    // Update timer and pan detection
    if (flag_RecipeInstructionRunning_Ind && flag_StirrerPumpScreenActive_ind == 0)
    {
      static uint16_t Last_RecipeInstructionSecs_Ind = 0, audio_count = 0;
      if (Last_RecipeInstructionSecs_Ind != RecipeInstructionSecs_Ind)
      {
        if (cur_instruction_sel_index == 0)
        {
          if (power_count == 0)
          {
            Ind_Power = SAFE_IND_POWER(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
            IndController_SetPower(Ind_Power);
            IndController_PowerOn(1);
          }
          if (power_count == 40)
          {
            power_count++;
          }
          else
          {
            if (power_count < 40)
              power_count++;
            if (power_count == 40)
            {
              if (Indcontroller_IndCurr() > 130)
                strcpy(Pan_type, "SS");
              else
                strcpy(Pan_type, "AL");
            }
          }
        }
        else
        {
          power_count = 0;
        }

        Last_RecipeInstructionSecs_Ind = RecipeInstructionSecs_Ind;
        Display_PrintTimeMin(DISP_IND, RecipeInstructionSecs_Ind);

        if (audio_count == 0 && cur_audio_index <= 2)
        {
          if (AudioController_IsPlaying() == false)
          {
            AudioController_PlayFile_Name("I Start");
            audio_count = 1;
          }
        }
        else if (audio_count == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && Check_LimitandPogoPins() == 0 && cur_audio_index <= 2)
        {
          if (AudioController_IsPlaying() == false)
          {
            AudioController_PlayFile_Name("M Started");
            audio_count++;
          }
        }
        else if (cur_audio_index == 2 && AudioController_IsPlaying() == false)
        {
          // FIX (audio decouple): Induction is already switched on
          // immediately at step start (see the block above). Re-issuing
          // SetPower/PowerOn here, tied only to this cosmetic audio cue,
          // was redundant and made it look (in the logs) like real
          // heating only began once this clip played. Audio-only now.
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioQ);
          cur_audio_index++;
        }
        else if (cur_audio_index == 3 && AudioController_IsPlaying() == false)
        {
          audio_count = 0;
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioU);
          cur_audio_index++;
        }

        if ((struct_recipeInstructions[cur_instruction_sel_index].Threshold != 0) || (struct_recipeInstructions[cur_instruction_sel_index].Threshold != NULL))
        {
          if (oil_temp >= struct_recipeInstructions[cur_instruction_sel_index].Threshold)
          {
            Last_RecipeInstructionSecs_Ind = 0;
            RecipeInstructionSecs_Ind = 0;
          }
          else if ((oil_temp != struct_recipeInstructions[cur_instruction_sel_index].Threshold) && (RecipeInstructionSecs_Ind == 5))
          {
            RecipeInstructionSecs_Ind += 30;
            memset(data, 0, sizeof(data));
            sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
            Debug::println(data);
            BLE_SendData(data);
          }
        }
      }
    }

    if (last_flag_PumpOn == true && flag_PumpOn == false)
    {
      Display_pump(0);
      Display_pump_mag(0);
      if (flag_StirrerOn && speed_stirrer > 0)
      {
        Serial.println("[STIRRER] Keeping stirrer icon ON");
        Display_stirrer(1);
        Display_stirrer_mag(1);
      }
      last_flag_PumpOn = false;
    }
    else if (flag_PumpOn == true)
    {
      last_flag_PumpOn = true;
    }

    if (flag_RecipeInstructionRunning_Mag && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && flag_StirrerPumpScreenActive_mag == 0)
    {
      static uint16_t Last_RecipeInstructionSecs_Mag = 0;
      if (Last_RecipeInstructionSecs_Mag != RecipeInstructionSecs_Mag)
      {
        Last_RecipeInstructionSecs_Mag = RecipeInstructionSecs_Mag;
        Display_PrintTimeMin(DISP_MAG, RecipeInstructionSecs_Mag);

        if ((struct_recipeInstructions[cur_instruction_sel_index].Threshold != 0) || (struct_recipeInstructions[cur_instruction_sel_index].Threshold != NULL))
        {
          if (oil_temp >= struct_recipeInstructions[cur_instruction_sel_index].Threshold)
          {
            Last_RecipeInstructionSecs_Mag = 0;
            RecipeInstructionSecs_Mag = 0;
          }
          else if ((oil_temp != struct_recipeInstructions[cur_instruction_sel_index].Threshold) && (RecipeInstructionSecs_Mag <= 5))
          {
            RecipeInstructionSecs_Mag += 30;
            memset(data, 0, sizeof(data));
            sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
            Debug::println(data);
            BLE_SendData(data);
          }
        }
      }
    }

    // Loading next step
    if (last_cur_instruction_sel_index != cur_instruction_sel_index)
    {
      if (cur_instruction_sel_index > 0)
        cur_audio_index = 0;
      memset(data, 0, sizeof(data));
      sprintf(data, "INSTR=%d,count=%d", cur_instruction_sel_index, recipeInstructions_counts);
      BLE_SendData(data);
      Debug::println(data);
      last_cur_instruction_sel_index = cur_instruction_sel_index;
      Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
      Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
      mag_severity = 0;
      idle = 0;
      wait_time = 0;
      warm_time = 0;
      RecipeInstructionSecs_Idle = 0;
      wait_count = 0;
      if (struct_recipeInstructions[cur_instruction_sel_index].skip == 1)
      {
        flag_BleButtonPressed = 1;
      }
      LID_STATUS = struct_recipeInstructions[cur_instruction_sel_index].lid_Open;
      RecipeInstructionSecs_Ind = 0;
      RecipeInstructionSecs_Mag = 0;
      flag_RecipeInstructionCompleted_Ind = 0;
      flag_RecipeInstructionCompleted_Ind = 0;
    }
  }
}
void SM_Func_FryCooking()
{
  static bool flag_PauseMagPogoPins = 0, flag_PauseMagUser = 0;
  static bool flag_PauseIndUser = 0;
  static uint16_t wait_count = 0;
  static bool flag_StirrerPumpScreenActive_mag = 0, flagstirrer = 0, flagpump = 0, flag_StirrerPumpScreenActive_ind = 0;
  static uint8_t index_StirrerPumpScreen = 0;
  static int8_t stirrer_enc = 0, power_count = 0;
  // Debug::printf("RecipeInstructionSecs_Ind= %d %d \r\n",RecipeInstructionSecs_Ind,RecipeInstructionSecs_Ind);
  if (Spiffs_write_protected_ble == 0)
  {

    // check warm and wait time
    if (struct_recipeInstructions[cur_instruction_sel_index].warm_time > 0 || struct_recipeInstructions[cur_instruction_sel_index].wait_time > 0)
    {
      // Load wait time or warm time timer in user is not providing further step
      if (RecipeInstructionSecs_Ind == 0 && RecipeInstructionSecs_Mag == 0 && flag_RecipeInstructionCompleted_Ind == 0 && flag_RecipeInstructionCompleted_Mag == 0 && cur_audio_index >= 2 || (flag_ProcessPauseMag == 1))
      {
        static uint16_t Last_RecipeInstructionSecs_Idle = 0;
        //  Debug::printf("RecipeInstructionSecs_Ind= %d %d \r\n",RecipeInstructionSecs_Ind,RecipeInstructionSecs_Ind);
        if (idle == 0)
        {
          warm_time = 0;
          wait_time = 0;
          // if((cur_instruction_sel_index + 1 < recipeInstructions_counts))
          // {
          if (warm_time == 0 && wait_time == 0)
          {
            flag_RecipeInstruction_idle = 1;
            wait_count = 0;

            if (flag_BleButtonPressed == true && (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == MagError_LID_OPEN) || (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == 0))
            {
              RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
              // RecipeInstructionSecs_Idle +=60;
            }
            else if (flag_BleButtonPressed == false)
            {
              if (cur_instruction_sel_index == 0)
                RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
              else
                RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index - 1].warm_time + struct_recipeInstructions[cur_instruction_sel_index - 1].wait_time;
            }
            else
            {
              RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
            }
            wait_time = 1;
            Ind_Power = 40;
            IndController_SetPower(Ind_Power);
            IndController_PowerOn(1);
            Display_PrintPower(DISP_IND, Ind_Power);
            Debug::printf("RecipeInstructionSecs_Ind1= %d %d \r\n", RecipeInstructionSecs_Ind, RecipeInstructionSecs_Idle);
          }
          // Debug::printf("RecipeInstructionSecs_Ind1= %d %d \r\n",RecipeInstructionSecs_Ind,RecipeInstructionSecs_Idle);
          if (RecipeInstructionSecs_Idle == 0)
          {
            Last_RecipeInstructionSecs_Idle = 0;
          }
          idle = 1;
        }
        else
        {

          if (Last_RecipeInstructionSecs_Idle != RecipeInstructionSecs_Idle)
          {
            wait_count++;
            if ((wait_count % 10 == 0 && flag_BleButtonPressed == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1) || (wait_count % 10 == 0 && flag_ProcessPauseMag == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1))
            {
              AudioController_PlayFile_Name("openlid");
            }
            else if ((wait_count % 60 == 0 && flag_BleButtonPressed == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0) || (wait_count % 10 == 0 && flag_ProcessPauseMag == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0))
            {
              AudioController_PlayFile_Name("closelid");
            }
            if (wait_count == 2 && (flag_BleButtonPressed == 1 || RecipeInstructionSecs_Ind > 0) && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == 0)
            {
              // if(AudioController_IsPlaying()== false)
              AudioController_Stop();
              AudioController_PlayFile_Name("openlid");
            }
            if (wait_count == 2 && (flag_BleButtonPressed == 1 || RecipeInstructionSecs_Ind > 0 || RecipeInstructionSecs_Mag > 0) && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
            {
              AudioController_Stop();
              AudioController_PlayFile_Name("closelid");
            }
            if (wait_count / 10 == 6 && wait_count % 10 == 0)
            {
              if (mag_severity == 0)
              {
                float temp = 0;
                Debug::println("Enter mag _severity");
                if (struct_recipeInstructions[cur_instruction_sel_index].mag_Serevity == 1 && flag_BleButtonPressed == true && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
                {

                  Debug::println("Enter mag _severity");
                  mag_severity = 1;
                  temp = struct_recipeInstructions[cur_instruction_sel_index].Ind_makeuptime;
                  struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime += (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime * (temp / 100));
                  Debug::printf("Enter mag _severity =%d /r/n", struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime);
                  char data[100] = "";
                  sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime);
                  Debug::println(data);
                  BLE_SendData(data);
                }
                else if (struct_recipeInstructions[cur_instruction_sel_index].mag_Serevity == 1 && RecipeInstructionSecs_Mag > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
                {
                  temp = struct_recipeInstructions[cur_instruction_sel_index].Ind_makeuptime;
                  Debug::println("Enter mag _severity");
                  mag_severity = 1;
                  RecipeInstructionSecs_Ind += (RecipeInstructionSecs_Mag * (temp / 100));
                  IndController_SetPower(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
                  IndController_PowerOn(1);
                  flag_ProcessPauseMag = 0;
                  RecipeInstructionSecs_Mag = 0;
                  flag_RecipeInstructionRunning_Ind = 1;
                  flag_RecipeInstructionRunning_Mag = 0;
                  flag_RecipeInstructionCompleted_Mag = 1;
                  flag_ProcessPauseMag = 0;
                  flag_PauseMagPogoPins = 0;
                  wait_time = 1;
                  warm_time = 1;

                  Display_PrintMenu(DISP_MAG, (String) "OFF");
                  RecipeInstructionSecs_Mag = 0;
                  // RecipeInstructionSecs_Mag=0;
                  Debug::printf("Enter mag _severity =%d /r/n", RecipeInstructionSecs_Ind);
                  char data[100] = "";
                  sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
                  Debug::println(data);
                  BLE_SendData(data);
                }
              }
            }
            if ((struct_recipeInstructions[cur_instruction_sel_index - 1].wait_time + struct_recipeInstructions[cur_instruction_sel_index].warm_time) - struct_recipeInstructions[cur_instruction_sel_index].warm_time == RecipeInstructionSecs_Idle)
            {
              warm_time = 1;
              wait_time = 0;
              Ind_Power = 40;
              IndController_SetPower(Ind_Power);
              IndController_PowerOn(0);
              Debug::println("Enter wait_time");
            }

            if (wait_count == 4)
            {
              Debug::println("induction on");
              wait_time = 1;
              warm_time = 0;
              Ind_Power = 40;
              IndController_SetPower(Ind_Power);
              IndController_PowerOn(1);
              //  Display_PrintPower(DISP_IND,40);
              Debug::println("induction on ");
            }
            Debug::printf("RecipeInstructionSecs_Ind2= %d %d %d %d %d \r\n", Ind_Power, RecipeInstructionSecs_Idle, wait_time, warm_time, wait_count);
            Last_RecipeInstructionSecs_Idle = RecipeInstructionSecs_Idle;
            // Debug::printf("timer =%d/r/n",RecipeInstructionSecs_Mag) ;
            Display_PrintTimeMin(DISP_IND, (uint32_t)RecipeInstructionSecs_Idle);
            if ((RecipeInstructionSecs_Idle == 0) && (cur_instruction_sel_index + 1 < recipeInstructions_counts) && wait_count > 4)
            {
              wait_count = 0;
              AudioController_PlayFile_Name("manual");
              Debug::printf("RecipeInstructionSecs_Ind3= %d %d \r\n", RecipeInstructionSecs_Ind, RecipeInstructionSecs_Idle);
              manual_mode = 1;
              flag_ButLongPressIndDet = 1;
              BLE_SendData("Manual Mode");
            }
            else if ((RecipeInstructionSecs_Idle == 480 || RecipeInstructionSecs_Idle == 479 || RecipeInstructionSecs_Idle == 300 || RecipeInstructionSecs_Idle == 299) && (cur_instruction_sel_index + 1 >= recipeInstructions_counts))
            {
              // Display_PrintMenu(DISP_IND,"Food overcooked");
              if (RecipeInstructionSecs_Idle == 480 || RecipeInstructionSecs_Idle == 299)
                AudioController_PlayFile_Name("recipe");
              else
                AudioController_PlayFile_Name("complete");
            }
            else if (RecipeInstructionSecs_Idle == 0)
            {
              Ind_Power = 60;
              IndController_SetPower(Ind_Power);
              // AudioController_PlayFile_Name("manual");
              flag_ButLongPressIndDet = 1;
            }
          }
        }
      }
      else
      {

        // Debug::printf("RecipeInstructionSecs_Ind= %d %d %d %d \r\n",RecipeInstructionSecs_Ind, RecipeInstructionSecs_Mag , flag_RecipeInstructionCompleted_Ind, flag_RecipeInstructionCompleted_Mag);
      }
    }
    else
    {
      if ((flag_ProcessPauseMag == 1) || flag_BleButtonPressed)
      {
        if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == MagError_LID_OPEN)
        {
          static uint32_t p_data = 0;
          if ((millis() - p_data) > 20000)
          {
            p_data = millis();
            AudioController_PlayFile_Name("closelid");
          }
        }
        if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == 0)
        {
          static uint32_t p_data = 0;
          if ((millis() - p_data) > 20000)
          {
            p_data = millis();
            AudioController_PlayFile_Name("openlid");
          }
        }
      }
    }

    // For Back to idle
    if (flag_ButLongPressIndDet || flag_ButLongPressMagDet || flag_BleButLongPressIndDet)
    {
      flag_ButLongPressIndDet = 0;
      flag_ButLongPressMagDet = 0;
      flag_BleButLongPressIndDet = 0;
      cur_instruction_sel_index = 0;
      flag_RecipeInMode = 0;
      flag_DispUpdateDisable_Ind = 0;
      flag_DispUpdateDisable_Mag = 0;
      RecipeInstructionSecs_Ind = 0;
      flag_RecipeInstruction_idle = 0;
      idle = 1;
      wait_time = 1;
      warm_time = 1;
      flag_ProcessBusy = 0;
      flag_ProcessPauseMag = 0;
      flag_ProcessPauseInd = 0;
      Log_execution.recipe_mode = 0;
      Log_execution.Ingredient_mode = 0;
      Log_execution.Cooking_mode = 0;
      flag_RecipeInstructionRunning_Ind = 0;
      flag_RecipeInstructionRunning_Mag = 0;
      IndController_SetPower(40);

      IndController_PowerOn(0);

      Mag_Off();
      StirrerOff();
      Display_ShowMenu();
      if (manual_mode == 0)
      {
        BLE_SendData("stop=100");
      }
      UpdateLog(1, 0, 0);
      // All Completed
      if (flag_RecipeSelfromInd)
      {
        // Debug::printf("%d\r\n", __LINE__);
        //  Display_PrintInstruction(DISP_MAG, struct_recipeInstructions[cur_instruction_sel_index].text);
        //  Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);

        statMachine_Ind.transitionTo(sm_ind_idle);
      }
      else
      {
        // Debug::printf("%d\r\n", __LINE__);
        //  Display_PrintInstruction(DISP_MAG, struct_recipeInstructions[cur_instruction_sel_index].text);
        //  Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
        statMachine_Mag.transitionTo(sm_mag_idle);
      }
      return;
    }

    // execute once
    if (flag_RecipeSelfromInd)
    {
      if (statMachine_Ind.executeOnce)
      {
        static bool Forward_once = 0;
        char data[20] = "";
        sprintf(data, "INSTR=%d", cur_instruction_sel_index);
        // BLE_SendData("INSTR_RUN=START");
        flag_RecipeInstructionCompleted_Mag = 0;
        flag_RecipeInstructionCompleted_Ind = 0;
        Debug::printf("%s\r\n", data);
        power_count = 0;
        // AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioP);
        //  Debug::printf("%d\r\n", __LINE__);
        Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
        Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
        if (BLE_Connected == 1)
        {
          flag_ProcessBusy = 0;
          flag_ButIndDet = 1;
          flag_BleButtonPressed = 1;
        }
      }
    }
    else
    {
      if (statMachine_Mag.executeOnce)
      {
        static bool Forward_once = 0;
        char data[20] = "";
        sprintf(data, "INSTR=%d", cur_instruction_sel_index);
        // BLE_SendData("INSTR_RUN=START");
        Debug::printf("mag=%s\r\n", data);
        power_count = 0;
        flag_RecipeInstructionCompleted_Mag = 0;
        flag_RecipeInstructionCompleted_Ind = 0;
        Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
        Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
        if (BLE_Connected == 1 && Forward_once == 0)
        {
          //  flag_ButMagDet=1;
          // Forward_once =1;
        }
      }
    }

    if (statMachine_Mag.executeOnce)
    {
      AudioController_Stop();
    }
    else if (statMachine_Ind.executeOnce)
    {
      AudioController_Stop();
    }

    // recipe audio of ingredient and action only
    if (cur_audio_index < 2)
    {
      // AudioController_Stop();
      static int count = 0;
      ++count;
      if (AudioController_IsPlaying() == false || count == 90)
      {
        count = 0;
        if (cur_audio_index == 0)
        {
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioP);
        }
        else if (cur_audio_index == 1)
        {
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioI);
        }

        flag_RecipeInstructionCompleted_Mag = 0;
        flag_RecipeInstructionCompleted_Ind = 0;
        cur_audio_index++;
      }
      // delay(3);
      // cur_audio_index++;
    }

    // After audio index> 2 checking any error executing further step
    if (cur_audio_index >= 2 && AudioController_IsPlaying() == false)
    {
      if (flag_ProcessBusy == 0)
      {
        // Debug::println("wait");
        if ((struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1 && Check_LimitandPogoPins() == MagError_LID_OPEN) || (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == 0) || mag_severity == 1 || struct_recipeInstructions[cur_instruction_sel_index].skip == 1)
        {
          if (flag_ButMagDet || flag_ButIndDet || flag_BleButtonPressed)
          {
            Debug::printf("recipe condition %d real %d", struct_recipeInstructions[cur_instruction_sel_index].lid_Open, Check_LimitandPogoPins());
            warm_time = 1;
            wait_time = 1;
            if (flag_BleButtonPressed)
            {
              // RecipeInstructionSecs_Idle = 600;
              flag_BleButtonPressed = 0;
            }

            if (flag_ButMagDet)
            {
              flag_ButMagDet = 0;
            }

            if (flag_ButIndDet)
            {
              flag_ButIndDet = 0;
            }
            // AudioController_PlayFile(struct_recipeInstructions[cur_instruction_sel_index].audio2);
            if (AudioController_IsPlaying() == false)
            {
              Debug::println(struct_recipeInstructions[cur_instruction_sel_index].audioP);
              // AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioP);
              Debug::println("done");
            }

            flag_ProcessBusy = 1;
            Debug::printf("Ble Data is  INSTR_RUN=START\r\n");
            BLE_SendData("INSTR_RUN=START");
            // Turn On Induction

            if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == 1)
            {
              speed_stirrer = Low;
              StirrerOn();
            }
            else if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == 2)
            {
              speed_stirrer = Med;
              StirrerOn();
            }
            else if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == 3)
            {
              speed_stirrer = High;
              StirrerOn();
            }
            else if (struct_recipeInstructions[cur_instruction_sel_index].stirrerspeed == 4)
            {
              speed_stirrer = Vhigh;
              StirrerOn();
            }
            else
            {
              speed_stirrer = 0;
              StirrerOff();
            }
            if (struct_recipeInstructions[cur_instruction_sel_index].pumpontime > 0)
            {
              flag_PumpOn = 1;
              PumpRunSecs = struct_recipeInstructions[cur_instruction_sel_index].pumpontime;
            }

            if (struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime > 0)
            {
              Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
              IndController_SetPower(Ind_Power);
              IndController_PowerOn(1);
              flag_RecipeInstruction_idle = 0;
              flag_RecipeInstructionCompleted_Ind = 0;
              Debug::printf("Ind Turned On\r\n");
              RecipeInstructionSecs_Ind = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime;
              //  Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
              flag_RecipeInstructionRunning_Ind = 1;
              //  idle=0;
              wait_time = 1;
              // AudioController_PlayFile(68);
            }
            else
            {
              flag_RecipeInstructionCompleted_Ind = 1;
              Debug::printf("Ind Turned Off\r\n");
              IndController_SetPower(40);
              IndController_PowerOn(0);
              // AudioController_PlayFile(70);
            }

            // Turn On Mag
            if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0)
            {
              flag_RecipeInstruction_idle = 0;
              flag_RecipeInstructionCompleted_Mag = 0;
              Debug::printf("Mag Turned On\r\n");
              if (Check_LimitandPogoPins() == MagError_LID_OPEN)
              {
                Mag_Off();
              }
              else
              {
                Mag_On();
              }
              if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
              {
                Display_PrintMenu(DISP_MAG, (String) "OFF");
                if (struct_recipeInstructions[cur_ingre_sel_index].lid_Open == 0)
                {
                }
                else
                {
                  RecipeInstructionSecs_Mag = 0;
                }
              }
              else
              {
                Mag_Power = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnPower;
                if (flag_BleProcessTimeChanged_Mag == 1)
                {
                  RecipeInstructionSecs_Mag = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime;
                  RecipeInstructionSecs_Mag += BleProcessTimeValue_Mag;
                  flag_BleProcessTimeChanged_Mag = 0;
                }
                else
                  RecipeInstructionSecs_Mag = struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime;
                // MaxMagOn_time=  RecipeInstructionSecs_Mag;
              }
              flag_RecipeInstructionRunning_Mag = 1;
              // idle=0;
              wait_time = 1;
              // if (AudioController_IsPlaying() == false)
              //  AudioController_PlayFile(65);
            }
            else
            {
              if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
              {
                flag_RecipeInstructionRunning_Mag = 1;
                Display_PrintMenu(DISP_MAG, (String) "OFF");
              }
              if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
              {
                flag_RecipeInstructionRunning_Mag = 1;
                Display_PrintMenu(DISP_MAG, (String) "OFF");
              }
              flag_RecipeInstructionCompleted_Mag = 1;
              Debug::printf("Mag Turned Off--4\r\n");
              Mag_Off();
              // AudioController_PlayFile_Name("M_Stopped");
            }
          }
        }
        else
        {
          static uint16_t play_audio = 0;
          if (struct_recipeInstructions[cur_instruction_sel_index].warm_time == 0 && struct_recipeInstructions[cur_instruction_sel_index].wait_time == 0)
          {
            if (flag_BleButtonPressed)
            {
              //  if(struct_recipeInstructions[cur_instruction_sel_index].lid_Open ==0 && Check_LimitandPogoPins()==MagError_LID_OPEN)
              //  {
              //     static uint32_t p_data=0;
              //     if((millis()-p_data)>10000)
              //     {
              //       p_data = millis();
              //       AudioController_PlayFile_Name("closelid");
              //     }
              //  }
              //   if(struct_recipeInstructions[cur_instruction_sel_index].lid_Open ==1 && Check_LimitandPogoPins()==0)
              //   {
              //     static uint32_t p_data=0;
              //     if((millis()-p_data)>10000)
              //     {
              //       p_data = millis();
              //       AudioController_PlayFile_Name("openlid");

              //     }
              //   }
            }
          }
          if (RecipeInstructionSecs_Idle >= 0 && wait_count == 0 && idle == 0)
          {
            flag_RecipeInstruction_idle = 1;
            idle = 0;
            RecipeInstructionSecs_Idle = struct_recipeInstructions[cur_instruction_sel_index].warm_time + struct_recipeInstructions[cur_instruction_sel_index].wait_time;
          }
          if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == MagError_LID_OPEN)
          {
            if (play_audio == 0 && flag_BleButtonPressed == true)
            {
              // AudioController_PlayFile_Name("closelid");
              play_audio = 1;
            }
            play_audio++;
          }
        }
      }
      else
      {

        static bool flag_PauseIndError = 0;
        static uint16_t audio_play = 0, err_cnt = 0;
        // ProcessBusy in Cooking Mode
        // if instruction completed load to next instruction and recipe completed load to idle
        if (flag_RecipeInstructionCompleted_Ind && flag_RecipeInstructionCompleted_Mag)
        {
          Debug::printf("Ind Turned Off\r\n");
          // Debug::printf("Mag Turned Off\r\n");
          StirrerOff();
          Mag_Off();
          IndController_SetPower(100);
          // IndController_PowerOn(0);
          flag_RecipeInstructionCompleted_Ind = 0;
          flag_RecipeInstructionCompleted_Mag = 0;

          flag_RecipeInstructionRunning_Mag = 0;
          flag_RecipeInstructionRunning_Ind = 0;
          flag_RecipeInstruction_idle = 1;
          flag_ProcessBusy = 0;
          idle = 0;
          wait_time = 0;
          warm_time = 0;
          RecipeInstructionSecs_Idle = 0;
          wait_count = 0;
          char data[50] = "";
          sprintf(data, "INSTR_RUN=COMPLETE", recipe_names[cur_recipe_sel_index]);
          Debug::printf("Ble Data is %s\r\n", data);
          BLE_SendData(data);
          Enc_Timechg = 0;
          cur_instruction_sel_index++;

          // Debug::printf("cur_instruction_sel_index %d \r\n", cur_instruction_sel_index);
          UpdateLog(1, 0, 0);

          if (cur_instruction_sel_index >= recipeInstructions_counts)
          {
            cur_instruction_sel_index = 0;
            last_cur_instruction_sel_index = 0;

            char data[50] = "";
            sprintf(data, "RECIPE=COMPLETE");
            Debug::printf("Ble Data is IND %s\r\n", data);
            BLE_SendData(data);
            Log_execution.Cooking_mode = 0;
            Display_ShowMenu();

            // All Completed
            if (flag_RecipeSelfromInd)
            {
              Debug::printf("Ble Data is IND %s\r\n", data);
              // Debug::printf("%d\r\n", __LINE__);
              //  Display_PrintInstruction(DISP_MAG, struct_recipeInstructions[cur_instruction_sel_index].text);
              //  Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);

              flag_RecipeInMode = 0;
              flag_DispUpdateDisable_Ind = 0;
              flag_DispUpdateDisable_Mag = 0;
              flag_RecipeInstruction_idle = 0;
              // statMachine_Ind.transitionTo(sm_ind_idle);

              flag_DispUpdateDisable_Ind = 1;
              flag_DispUpdateDisable_Mag = 1;

              // cur_recipe_sel_index = 0;

              flag_FryselfromInd = 1;
              flag_FryselfromMag = 0;
              recoverythershold = 0;
              flag_FryInMode = 1;
              Threshold_temp_fry = struct_recipeInstructions[cur_instruction_sel_index].Threshold;
              Log_execution.Fry_mode = 1;
              // Display_PrintRecipe(DISP_IND, recipe_names[cur_recipe_sel_index]);
              Quickfrymode = 0;
              update_data = 0;
              magon_first = 0;
              flag_FryStartRunning_Ind = 1;
              wait_time = 1;
              warm_time = 1;
              Ind_Power = 100;
              IndController_SetPower(100);
              IndController_PowerOn(1);
              AudioController_PlayFile_Name("I Start");
              Debug::println("Enter Fry Mode");
              fry_lid_close = 0;
              BLE_SendData("FRYQUICKSTART=START");
              // Display_PrintMenu(DISP_MAG, "FRY");
              Display_PrintFry(DISP_MAG, " Set time", "Microwave");
              statMachine_Ind.transitionTo(sm_ind_fry);
            }
            else
            {
              // Serial.printf("%d\r\n", __LINE__);
              //  Display_PrintInstruction(DISP_MAG, struct_recipeInstructions[cur_instruction_sel_index].text);
              //  Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);

              flag_RecipeInMode = 0;
              flag_DispUpdateDisable_Ind = 0;
              flag_DispUpdateDisable_Mag = 0;
              flag_RecipeInstruction_idle = 0;
              // statMachine_Mag.transitionTo(sm_mag_idle);

              flag_DispUpdateDisable_Ind = 1;
              flag_DispUpdateDisable_Mag = 1;

              cur_recipe_sel_index = 0;

              // flag_RecipeSelfromInd = 0;
              // flag_RecipeSelfromMag = 1;
              flag_FryselfromInd = 0;
              flag_FryselfromMag = 1;
              recoverythershold = 0;
              flag_FryInMode = 1;
              Threshold_temp_fry = struct_recipeInstructions[cur_instruction_sel_index].Threshold;
              Log_execution.Fry_mode = 1;
              Quickfrymode = 0;
              update_data = 0;
              magon_first = 0;
              flag_FryStartRunning_Ind = 1;
              wait_time = 1;
              warm_time = 1;
              // if(Check_Limit()==0)
              // {
              Ind_Power = 100;
              IndController_SetPower(100);
              IndController_PowerOn(1);
              AudioController_PlayFile_Name("I Start");
              BLE_SendData("FRYQUICKSTART=START");
              // }
              // else
              // {
              //     Ind_Power=40;
              //   IndController_SetPower(40);
              //   IndController_PowerOn(1);
              //   AudioController_PlayFile_Name("induction_beep");
              //   //AudioController_PlayFile_Name("I Start");

              // }
              // Debug::println("Enter Fry Mode");
              Display_PrintFry(DISP_MAG, " Set time", "Microwave");
              // Display_PrintRecipe(DISP_IND, recipe_names[cur_recipe_sel_index]);
              statMachine_Mag.transitionTo(sm_mag_fry);
            }
          }
        }
        // if induction is running and magnetron time is completed
        if (flag_RecipeInstructionRunning_Ind && flag_RecipeInstructionCompleted_Ind)
        {
          if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
          {
            Debug::printf("Ind Turned Off--0\r\n");
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionCompleted_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
            IndController_PowerOn(0);
            StirrerOff();
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            Debug::printf("Ind Turned Off--1\r\n");
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
            flag_RecipeInstructionCompleted_Ind = 1;
            flag_RecipeInstructionCompleted_Mag = 1;
            IndController_PowerOn(0);
          }
          else
          {
            Debug::printf("Ind Turned Off--2\r\n");
            flag_RecipeInstructionRunning_Ind = 0;
            IndController_PowerOn(0);
            // AudioController_PlayFile(70);
            AudioController_PlayFile_Name("I Stopped");
            Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
          }
        }
        // if magnetron is running and induction time is completed
        if (flag_RecipeInstructionRunning_Mag && flag_RecipeInstructionCompleted_Mag)
        {
          if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
          {
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            // Debug::printf("Mag Turned Off lid open\r\n");
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else if (struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && RecipeInstructionSecs_Ind > 0)
          {
            Mag_Off();
            flag_RecipeInstructionRunning_Mag = 1;
            flag_RecipeInstructionCompleted_Mag = 0;
          }
          else
          {
            Debug::printf("Mag Turned Off\r\n");
            Mag_Off();
            if (struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
              AudioController_PlayFile_Name("M_Stopped");
            // Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
            flag_RecipeInstructionRunning_Mag = 0;
          }
        }

        //********************Pause and Error Detection START  **************
        if ((flag_ProcessPauseMag == 0) && (flag_RecipeInstructionRunning_Mag))
        {
          // Debug::println("check mag");
          if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {
            //  Debug::printf("Mag Turned Off --1\r\n");
            // Mag_Off();
          }
          else if (Check_LimitandPogoPins() == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
          {

            Debug::println("check mag open case");
            //  Display_PrintError(DISP_MAG, "Lid close");
            flag_ProcessPauseMag = 1;
            flag_PauseMagPogoPins = 1;
            idle = 0;
            wait_time = 0;
            warm_time = 0;
            flag_RecipeInstructionRunning_Mag = 0;
            flag_RecipeInstructionRunning_Ind = 0;
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            AudioController_PlayFile_Name("openlid");
          }
          else if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
          {
            // delay(2);
            if (Check_LimitandPogoPins() == MagError_LID_OPEN)
            {
              Debug::println("check mag close");
              if (mag_severity == 1)
              {
                // flag_RecipeInstructionRunning_Mag = 0;
                Mag_Off();
              }
              else
              {
                Mag_Off();
                Display_PrintError(DISP_MAG, "Lid open");
                flag_ProcessPauseMag = 1;
                flag_PauseMagPogoPins = 1;
                idle = 0;
                wait_time = 0;
                warm_time = 0;
                flag_RecipeInstructionRunning_Mag = 0;
                flag_RecipeInstructionRunning_Ind = 0;
                BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
                AudioController_PlayFile_Name("check_food");
              }
            }
          }
          // else if (Check_LimitandPogoPins() != 0)
          // {
          //   // char data[20] = "MAG=PAUSE";
          //   // BLE_SendData(data);

          //   // Debug::printf("Pogo pin error\r\n");
          //   flag_RecipeInstructionRunning_Mag = 0;
          //   Debug::printf("Mag Turned Off --1\r\n");
          //   Mag_Off();
          //  // AudioController_PlayFile(66);

          //   uint8_t p = Check_LimitandPogoPins();
          //   char e[20] = "";

          //   // if (p <= 3)
          //   // {
          //   //   sprintf(e, "PogoPin %d", p);
          //   // }
          //   // else if (p == 4 || p == 5)
          //   // {
          //   //   sprintf(e, "Limit %d", p - 3);
          //   // }
          //   // else
          //   // {
          //   //   sprintf(e, "Multiple");
          //   // }

          //   if (p == MagError_LEFT_ADJ)
          //   {
          //     sprintf(e, "Align Left", p);
          //   }
          //   else if (p == MagError_RIGHT_ADJ)
          //   {
          //     sprintf(e, "Align Right", p);
          //   }
          //   else if (p == MagError_CENTER_ADJ)
          //   {
          //     sprintf(e, "Align Center", p);
          //   }
          //   else if (p == MagError_ALIGNMENT)
          //   {
          //     sprintf(e, "Align Pan", p);
          //   }
          //   else if (p == MagError_LID_OPEN)
          //   {
          //     sprintf(e, "Lid Open", p);
          //   }
          //    else if (p == MagError_NOPAN)
          //   {
          //     sprintf(e, "Place pan properly");
          //   }
          //   // else if (p == MagError_UNDCURR)
          //   // {
          //   //   sprintf(e, "Too Hot!");
          //   // }

          //   Display_PrintError(DISP_MAG, e);

          //   // Display_PrintMenu(DISP_MAG, "PAUSE");
          //   flag_ProcessPauseMag = 1;
          //   flag_PauseMagPogoPins = 1;
          //   idle=0;
          //    wait_time=0;
          // warm_time=0;
          // }

          // User Pause Detection
          if (flag_ButMagDet || flag_BleMagPause)
          {
            char data[20] = "MAG=PAUSE";
            BLE_SendData(data);

            flag_ButMagDet = 0;
            flag_BleMagPause = 0;
            // Debug::printf("Mag User Paused\r\n");
            Mag_Off();
            AudioController_PlayFile_Name("M Paused");
            flag_RecipeInstructionRunning_Mag = 0;
            Debug::printf("Mag Turned Off--2\r\n");
            Display_PrintMenu(DISP_MAG, "PAUSE");
            flag_ProcessPauseMag = 1;
            flag_PauseMagUser = 1;
            idle = 0;
            wait_time = 0;
            warm_time = 0;
          }
        }

        if (flag_ProcessPauseMag)
        {
          if (flag_PauseMagPogoPins)
          {
            if (mag_severity == 0)
            {
              if (Check_LimitandPogoPins() == 0 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0)
              {
                Debug::println("check mag close");
                BLE_SendData("MAG_RUN=START,IND_RUN=START,");
                flag_ProcessPauseMag = 0;
                flag_PauseMagPogoPins = 0;
                flag_RecipeInstructionRunning_Mag = 1;
                flag_RecipeInstructionRunning_Ind = 1;
                wait_time = 1;
                warm_time = 1;
                if (RecipeInstructionSecs_Mag > 0)
                {
                  Mag_On();
                }
                if (RecipeInstructionSecs_Mag == 0)
                {
                  Display_PrintTimeMin(DISP_MAG, (uint32_t)0);
                }
                Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
                IndController_SetPower(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
                IndController_PowerOn(1);
              }
              else if (Check_LimitandPogoPins() == MagError_LID_OPEN && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 1)
              {
                Debug::println("check mag open");
                BLE_SendData("MAG_RUN=START,IND_RUN=START,");
                flag_ProcessPauseMag = 0;
                flag_PauseMagPogoPins = 0;
                flag_RecipeInstructionRunning_Mag = 1;
                flag_RecipeInstructionRunning_Ind = 1;
                wait_time = 1;
                warm_time = 1;
                Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
                IndController_SetPower(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
                IndController_PowerOn(1);
              }
              else if (Check_LimitandPogoPins() == 0)
              {
                // char data[20] = "MAG=START";
                // BLE_SendData(data);

                // flag_ProcessPauseMag = 0;
                // flag_PauseMagPogoPins = 0;
                // flag_RecipeInstructionRunning_Mag = 1;
                // // Debug::printf("Mag Turned On\r\n");
                // Mag_On();
                // AudioController_PlayFile(65);
              }
            }
            // Debug::printf("%d\r\n",__LINE__);

            // if (flag_ButMagDet)
            // {
            //   Debug::printf("%d\r\n", __LINE__);
            //   flag_ButMagDet = 0;
            //   uint8_t p = Check_LimitandPogoPins();
            //   char e[20] = "";
            //   if (p <= 3)
            //   {
            //     sprintf(e, "PogoPin %d", p);
            //   }
            //   else if (p == 4 || p == 5)
            //   {
            //     sprintf(e, "Limit %d", p - 3);
            //   }
            //   else
            //   {
            //     sprintf(e, "Multiple");
            //   }
            //   Display_PrintError(DISP_MAG, e);
            // }
          }
          else if (flag_PauseMagUser)
          {
            if (flag_ButMagDet || flag_BleMagStart)
            {

              char data[20] = "MAG=START";
              BLE_SendData(data);

              flag_BleMagStart = 0;
              flag_ButMagDet = 0;
              flag_ProcessPauseMag = 0;
              flag_RecipeInstructionRunning_Mag = 1;
              flag_PauseMagUser = 0;
              // Debug::printf("Mag Turned On\r\n");
              Mag_On();
              AudioController_PlayFile_Name("M Started");
            }
          }
        }

        if ((flag_ProcessPauseInd == 0) && (flag_RecipeInstructionRunning_Ind))
        {
          static bool err_flag = 0;
          uint8_t error = 0;
          char e[30] = "";
          char data[50] = "";
          // User Pause Detection
          if (IndController_CheckNoPan() == 1)
          {
            error = IndController_CheckNoPan();
            Mag_Off();
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            sprintf(e, "No Pan", error);
            Display_PrintError(DISP_IND, e);
            // IndController_PowerOn(0);
            AudioController_PlayFile_Name("I Paused");

            flag_ProcessPauseInd = 1;
            flag_PauseIndError = 1;
            flag_RecipeInstructionRunning_Ind = 0;
            flag_RecipeInstructionRunning_Mag = 0;
          }
          if (IndController_ReadError() != 0 && IndController_ReadError() != 10)
          {
            audio_play = 0;
            err_cnt = 0;
            Mag_Off();
            BLE_SendData("MAG_RUN=PAUSE,IND_RUN=PAUSE,");
            flag_PauseIndError = 1;
            // Skip Pause and Directly Display Error
            error = IndController_ReadError();

            if (error == 2)
            {
              sprintf(e, "Circuit failure", error);
            }
            else if (error == 3)
            {
              sprintf(e, "IGBT over temperature", error);
            }
            else if (error == 4)
            {
              sprintf(e, "IGBT Sensor Failure", error);
            }
            else if (error == 5)
            {
              sprintf(e, "Oversurface overheated", error);
            }
            else if (error == 6)
            {
              sprintf(e, "surface sensor failure", error);
            }
            else if (error == 7)
            {
              sprintf(e, "overcurrent", error);
            }
            else if (error == 8)
            {
              sprintf(e, "overvoltage", error);
            }
            else if (error == 9)
            {
              sprintf(e, "undervoltage", error);
            }
            else if (error == 10)
            {
              sprintf(e, "communication failed", error);
            }

            Display_PrintError(DISP_IND, e);
            Debug::printf("Induction Error %d\r\n", error);
            sprintf(data, "Error=%s", e);
            BLE_SendData(data);
            //////////////////////////////////////////

            // TODO :Mag Stop
            // Display_PrintMenu(DISP_IND, "Pause");
            // flag_QuickStartPause_Ind = 1;
            // Debug::printf("Induction Paused\r\n");
            IndController_PowerOn(0);
            AudioController_PlayFile_Name("I Paused");

            flag_ProcessPauseInd = 1;
            flag_PauseIndError = 1;
            flag_RecipeInstructionRunning_Ind = 0;
            flag_RecipeInstructionRunning_Mag = 0;
            struct timeval tv;
            gettimeofday(&tv, NULL);
            if ((tv.tv_sec - time_sec) < 120 && err_no == error && errgen == 1)
            {
              errcount = errcount + 1;
            }
            else
            {
              errcount = 1;
            }
            err_cnt = 0;
            err_flag = 0;
          }
          if (flag_ButIndDet || flag_BleIndPause)
          {
            idle = 0;
            wait_time = 0;
            warm_time = 0;
            char data[20] = "IND=PAUSE";
            BLE_SendData(data);
            IndController_PowerOn(0);
            AudioController_PlayFile_Name("I Paused");

            flag_BleIndPause = 0;
            flag_ButIndDet = 0;

            // Debug::printf("Ind User Paused\r\n");
            flag_RecipeInstructionRunning_Ind = 0;
            // Debug::printf("Ind Turned Off\r\n");
            Display_PrintMenu(DISP_IND, "PAUSE");
            flag_ProcessPauseInd = 1;
            flag_PauseIndUser = 1;
          }
        }

        if (flag_ProcessPauseInd)
        {
          if (flag_PauseIndError)
          {
            if (IndController_ReadError() == 0 && IndController_CheckNoPan() == 0)
            {
              audio_play = 0;
              err_cnt = 0;
              flag_ProcessPauseInd = 0;
              flag_PauseIndError = 0;
              Mag_On();
              Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
              IndController_SetPower(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
              IndController_PowerOn(1);
              flag_RecipeInstructionRunning_Ind = 1;
              flag_RecipeInstructionRunning_Mag = 1;
              Nvs_Errcountupdate(0, 1, 0);
            }
            else
            {
              uint8_t err = IndController_ReadError();
              if (errcount <= 4)
              {
                // if(err_cnt>=0 && err_cnt<5)
                {
                  if (audio_play == 0 || audio_play == 500 || audio_play == 700)
                  {
                    char err_audio[20] = "";
                    sprintf(err_audio, "E%d", err);
                    if (audio_play <= 500)
                      AudioController_PlayFile_Name(err_audio);
                    if (audio_play >= 700 && err_cnt >= 5)
                    {
                      AudioController_PlayFile_Name("restart");
                      audio_play = 0;
                      err_cnt = 5;
                    }
                    // audio_play++;
                    // audio_play=0;
                    err_cnt++;
                    if (err_cnt < 5)
                      audio_play = 0;
                    Nvs_Errcountupdate(err, errcount, 1);
                  }
                  audio_play++;
                }
              }
              else
              {
                if (err_cnt == 0)
                  Display_PrintMenu(DISP_IND, "Contact to Support");
                if (audio_play == 0 || audio_play == 500 || audio_play == 700)
                {
                  char err_audio[20] = "";
                  sprintf(err_audio, "E%d", err);
                  if (audio_play <= 500)
                    AudioController_PlayFile_Name(err_audio);
                  if (audio_play >= 700 && err_cnt >= 5)
                  {
                    AudioController_PlayFile_Name("contact");
                    audio_play = 0;
                    err_cnt = 5;
                  }
                  // audio_play++;
                  if (err_cnt < 5)
                    audio_play = 0;
                  err_cnt++;
                  Nvs_Errcountupdate(err, errcount, 1);
                }
                audio_play++;
              }
              // audio_play++;
            }
          }
          if (flag_PauseIndUser)
          {
            if (flag_ButIndDet || flag_BleIndStart)
            {
              char data[20] = "IND=START";
              BLE_SendData(data);
              IndController_PowerOn(1);
              AudioController_PlayFile_Name("I Start");

              flag_BleIndStart = 0;
              flag_ButIndDet = 0;
              flag_ProcessPauseInd = 0;
              flag_RecipeInstructionRunning_Ind = 1;
              // Debug::printf("Ind Turned On\r\n");
              flag_PauseIndUser = 0;
            }
          }
        }

        //********************Pause and Error Detection END  **************

        ///////// stirrer and pump detection/////////////////////////
        if (flag_ButDoublePressIndDet)
        {
          flag_ButDoublePressIndDet = 0;
          flag_StirrerPumpScreenActive_ind = !(flag_StirrerPumpScreenActive_ind);
          if (flag_StirrerPumpScreenActive_ind == 1)
            Display_PrintMenu(DISP_IND, "STIRRER");
        }
        if (flag_ButDoublePressMagDet)
        {
          flag_ButDoublePressMagDet = 0;
          flag_StirrerPumpScreenActive_mag = !(flag_StirrerPumpScreenActive_mag);
          if (flag_StirrerPumpScreenActive_mag == 1)
            Display_PrintMenu(DISP_MAG, "STIRRER");
        }

        if (flag_StirrerPumpScreenActive_ind) // stirrer pump thershold selected from Induction Screen
        {
          if ((flag_ButIndDet || flag_BleButtonPressed) && flagstirrer == 0 && flagpump == 0)
          {
            // Debug::println("flag_ButIndDet Detected");
            flag_ButIndDet = 0;
            flag_BleButtonPressed = 0;
            if (index_StirrerPumpScreen == 0)
            {
              Debug::println("Stirrer Start");
              flagstirrer = 1;
              Display_PrintMenu(DISP_IND, "OFF");
              // Display_PrintMenu(DISP_IND, stir_mode);
            }
            else if (index_StirrerPumpScreen == 1)
            {
              flagpump = 1;
              Display_PrintTimeMin(DISP_IND, PumpRunSecs);
            }

            // flag_StirrerPumpScreenActive = 0;
          }
          else if ((flag_ButIndDet || flag_BleButtonPressed) && flagstirrer)
          {
            Display_PrintMenu(DISP_IND, "STIRRER");
            Debug::printf("mode selected=%d \n", stirrer_enc);
            if (stirrer_enc >= -4)
            {
              // StirrerOn();
              if (stirrer_enc == 1 || stirrer_enc == -1)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Low;
              }
              else if (stirrer_enc == 2 || stirrer_enc == -2)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Med;
              }
              else if (stirrer_enc == 3 || stirrer_enc == -3)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = High;
              }
              else if (stirrer_enc == 4 || stirrer_enc == -4)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Vhigh;
              }
              Debug::printf("speed=%d \n", speed_stirrer);
              StirrerOn();
            }
            if (stirrer_enc == 0)
            {
              Debug::println("off");
              StirrerOff();
            }
            flagstirrer = 0;
            flag_ButIndDet = 0;
            flag_BleButtonPressed = 0;
            stirrer_enc = 0;
          }
          else if ((flag_ButIndDet || flag_BleButtonPressed) && flagpump)
          {
            flag_PumpOn = 1;
            Display_PrintMenu(DISP_IND, "Pump");
            Debug::printf("Pump run sec =%d\n", PumpRunSecs);
            flagpump = 0;
            flag_ButIndDet = 0;
            flag_BleButtonPressed = 0;
          }
          if (flagpump)
          {
            Display_PrintTimeMin(DISP_IND, PumpRunSecs);
          }
          // if (flag_ButDoublePressIndDet)
          // {
          //   flag_ButDoublePressMagDet = 0;
          //   flag_StirrerPumpScreenActive = 0;
          // }

          // if encoder changed
          if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
          {

            // Movement Dir
            if (flagstirrer == 0 && flagpump == 0)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
              {
                if (index_StirrerPumpScreen < 1)
                {
                  index_StirrerPumpScreen++;
                }
              }
              else
              {
                if (index_StirrerPumpScreen > 0)
                {
                  index_StirrerPumpScreen--;
                }
              }

              if (index_StirrerPumpScreen == 0)
              {
                Display_PrintMenu(DISP_IND, "STIRRER");
              }
              else if (index_StirrerPumpScreen == 1)
              {
                Display_PrintMenu(DISP_IND, "PUMP");
              }
              // else if (index_StirrerPumpScreen == 2)
              // {
              //   Display_PrintMenu(DISP_IND, "Thershold Temperature");
              // }
            }
            else if (flagstirrer == 1)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
              {
                if (stirrer_enc < 4)
                {
                  stirrer_enc++;
                }
              }
              else
              {
                if (stirrer_enc > -4)
                {
                  stirrer_enc--;
                }
              }

              if (stirrer_enc == 0)
              {
                Display_PrintMenu(DISP_IND, "OFF");
                strcpy(stir_mode, "OFF");
              }
              else if (stirrer_enc == 1 || stirrer_enc == -1)
              {
                Display_PrintMenu(DISP_IND, "Low");
              }
              else if (stirrer_enc == 2 || stirrer_enc == -2)
              {
                Display_PrintMenu(DISP_IND, "Med");
              }
              else if (stirrer_enc == 3 || stirrer_enc == -3)
              {
                Display_PrintMenu(DISP_IND, "High");
              }
              else if (stirrer_enc == 4 || stirrer_enc == -4)
              {
                Display_PrintMenu(DISP_IND, "Very High");
              }
            }
            else if (flagpump)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
              {
                PumpRunSecs++;
              }
              else
              {
                if (PumpRunSecs > 0)
                  PumpRunSecs--;
              }
              Display_PrintTimeMin(DISP_IND, PumpRunSecs);
            }
          }
        }
        else if (flag_StirrerPumpScreenActive_mag == 1) // stirrer pump thershold selected from Magnetron Screen
        {
          if ((flag_ButMagDet || flag_BleButtonPressed) && flagstirrer == 0 && flagpump == 0)
          {
            // Debug::println("flag_ButIndDet Detected");
            flag_ButMagDet = 0;
            flag_BleButtonPressed = 0;
            if (index_StirrerPumpScreen == 0)
            {
              Debug::println("Stirrer Start");
              flagstirrer = 1;
              // Display_PrintMenu(DISP_MAG, "OFF");
              Display_PrintMenu(DISP_MAG, stir_mode);
            }
            else if (index_StirrerPumpScreen == 1)
            {
              flagpump = 1;
              Display_PrintTimeMin(DISP_MAG, PumpRunSecs);
            }

            // flag_StirrerPumpScreenActive = 0;
          }
          else if ((flag_ButMagDet || flag_BleButtonPressed) && flagstirrer)
          {
            Display_PrintMenu(DISP_MAG, "STIRRER");
            Debug::printf("mode selected=%d \n", stirrer_enc);
            if (stirrer_enc >= -4)
            {
              // StirrerOn();
              if (stirrer_enc == 1 || stirrer_enc == -1)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Low;
              }
              else if (stirrer_enc == 2 || stirrer_enc == -2)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Med;
              }
              else if (stirrer_enc == 3 || stirrer_enc == -3)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = High;
              }
              else if (stirrer_enc == 4 || stirrer_enc == -4)
              {
                if (flag_StirrerOn == 1)
                {
                  StirrerOff();
                  flag_StirrerOn = 0;
                  delay(10);
                }
                speed_stirrer = Vhigh;
              }
              Debug::printf("speed=%d \n", speed_stirrer);
              StirrerOn();
            }
            if (stirrer_enc == 0)
            {
              Debug::println("off");
              StirrerOff();
            }
            flagstirrer = 0;
            flag_ButMagDet = 0;
            flag_BleButtonPressed = 0;
            stirrer_enc = 0;
          }
          else if ((flag_ButMagDet || flag_BleButtonPressed) && flagpump)
          {
            flag_PumpOn = 1;
            Display_PrintMenu(DISP_MAG, "Pump");
            Debug::printf("Pump run sec =%d\n", PumpRunSecs);
            flagpump = 0;
            flag_ButMagDet = 0;
            flag_BleButtonPressed = 0;
          }
          if (flagpump)
          {
            Display_PrintTimeMin(DISP_MAG, PumpRunSecs);
          }
          // if (flag_ButDoublePressIndDet)
          // {
          //   flag_ButDoublePressMagDet = 0;
          //   flag_StirrerPumpScreenActive = 0;
          // }

          // if encoder changed
          if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG))
          {

            // Movement Dir
            if (flagstirrer == 0 && flagpump == 0)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
              {
                if (index_StirrerPumpScreen < 1)
                {
                  index_StirrerPumpScreen++;
                }
              }
              else
              {
                if (index_StirrerPumpScreen > 0)
                {
                  index_StirrerPumpScreen--;
                }
              }

              if (index_StirrerPumpScreen == 0)
              {
                Display_PrintMenu(DISP_MAG, "STIRRER");
              }
              else if (index_StirrerPumpScreen == 1)
              {
                Display_PrintMenu(DISP_MAG, "PUMP");
              }
              // else if (index_StirrerPumpScreen == 2)
              // {
              //   Display_PrintMenu(DISP_IND, "Thershold Temperature");
              // }
            }
            else if (flagstirrer == 1)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
              {
                if (stirrer_enc < 4)
                {
                  stirrer_enc++;
                }
              }
              else
              {
                if (stirrer_enc > -4)
                {
                  stirrer_enc--;
                }
              }

              if (stirrer_enc == 0)
              {
                Display_PrintMenu(DISP_MAG, "OFF");
                strcpy(stir_mode, "OFF");
              }
              else if (stirrer_enc == 1 || stirrer_enc == -1)
              {
                Display_PrintMenu(DISP_MAG, "Low");
              }
              else if (stirrer_enc == 2 || stirrer_enc == -2)
              {
                Display_PrintMenu(DISP_MAG, "Med");
              }
              else if (stirrer_enc == 3 || stirrer_enc == -3)
              {
                Display_PrintMenu(DISP_MAG, "High");
              }
              else if (stirrer_enc == 4 || stirrer_enc == -4)
              {
                Display_PrintMenu(DISP_MAG, "Very High");
              }
            }
            else if (flagpump)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
              {
                PumpRunSecs++;
              }
              else
              {
                if (PumpRunSecs > 0)
                  PumpRunSecs--;
              }
              Display_PrintTimeMin(DISP_MAG, PumpRunSecs);
            }
            LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
          }
        }
        else
        {
          /////////////////////////////////////////////////////////////
          // if encoder changed
          if (LastEncVal_Mag != Read_EncoderVal(ENC_MAG) && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && Check_LimitandPogoPins() == 0)
          {

            static uint32_t data_in_pos = 0, data_in_neg = 0;
            uint32_t data_out_pos = 0, data_out_neg = 0;

            if (flag_RecipeInstructionRunning_Mag == 1 && flag_ProcessPauseMag == 0 && RecipeInstructionSecs_Mag != 0)
            {
              if (LastEncVal_Mag > Read_EncoderVal(ENC_MAG))
              {
                if (RecipeInstructionSecs_Mag > 10)
                {
                  Enc_Timechg = 1;
                  Enc_count = 0;
                  Debug::println("mag_neg");
                  if (millis() - data_in_neg > 500)
                    enc_fastnegmag = 0;
                  if (enc_fastnegmag == 0)
                  {
                    data_in_neg = millis();
                  }
                  enc_fastnegmag++;
                  if (enc_fastnegmag > 2)
                  {
                    if (RecipeInstructionSecs_Mag > 70)
                      RecipeInstructionSecs_Mag -= 70;
                    else
                    {
                      if (RecipeInstructionSecs_Mag > 10)
                        RecipeInstructionSecs_Mag -= 10;
                    }
                    enc_fastnegmag = 0;
                    //  data_in_neg= millis();
                  }
                  else
                    RecipeInstructionSecs_Mag -= 10;

                  if (flag_RecipeInstruction_idle == 1)
                    RecipeInstructionSecs_Idle -= 10;
                }
              }
              else
              {
                Debug::println("mag_pos");
                Enc_Timechg = 1;
                Enc_count = 0;
                if (millis() - data_in_pos > 500)
                  enc_fastposmag = 0;
                if (enc_fastposmag == 0)
                {
                  data_in_pos = millis();
                }

                enc_fastposmag++;
                if (enc_fastposmag > 2)
                {

                  RecipeInstructionSecs_Mag += 70;
                  enc_fastposmag = 0;
                  //  data_in_neg= millis();
                }
                else
                  RecipeInstructionSecs_Mag += 10;
              }
            }
            LastEncVal_Mag = Read_EncoderVal(ENC_MAG);
          }
          // if encoder changed
          if (LastEncVal_Ind != Read_EncoderVal(ENC_IND))
          {
            static uint32_t data_in_pos = 0, data_in_neg = 0;
            uint32_t data_out_pos = 0, data_out_neg = 0;
            if (flag_RecipeInstructionRunning_Ind == 1 && flag_ProcessPauseMag == 0 && RecipeInstructionSecs_Ind != 0)
            {
              if (LastEncVal_Ind > Read_EncoderVal(ENC_IND))
              {
                if (RecipeInstructionSecs_Ind > 10)
                {
                  Enc_Timechg = 1;
                  Enc_count = 0;
                  if (millis() - data_in_neg > 500)
                    enc_fastnegind = 0;
                  if (enc_fastnegind == 0)
                  {
                    data_in_neg = millis();
                  }
                  enc_fastnegind++;
                  if (enc_fastnegind > 2)
                  {

                    if (RecipeInstructionSecs_Ind > 70)
                    {
                      RecipeInstructionSecs_Ind -= 70;
                    }
                    else
                    {
                      if (RecipeInstructionSecs_Ind > 10)
                        RecipeInstructionSecs_Ind -= 10;
                    }
                    enc_fastnegind = 0;
                    //  data_in_neg= millis();
                  }
                  else
                    RecipeInstructionSecs_Ind -= 10;
                  if (flag_RecipeInstruction_idle == 1)
                    RecipeInstructionSecs_Idle -= 10;
                }
              }
              else
              {
                Enc_Timechg = 1;
                Enc_count = 0;
                if (millis() - data_in_pos > 500)
                  enc_fastposind = 0;
                if (enc_fastposind == 0)
                {
                  data_in_pos = millis();
                }
                enc_fastposind++;
                if (enc_fastposind > 2)
                {
                  RecipeInstructionSecs_Ind += 70;
                  enc_fastposind = 0;
                  //  data_in_neg= millis();
                }
                else
                  RecipeInstructionSecs_Ind += 10;
              }
            }
            LastEncVal_Ind = Read_EncoderVal(ENC_IND);
            // Send Update to BLE
            //   char data[70] = "";
            //   // sprintf(data, "INDPROCESSTIME=%d", RecipeInstructionSecs_Ind);
            //   //sprintf(data,"magTime=%d,indTime=%d",RecipeInstructionSecs_Mag,RecipeInstructionSecs_Ind);
            //  // Debug::println(data);
            //  // BLE_SendData(data);
            //
          }
        }

        if (flag_BleProcessTimeChanged_Ind)
        {
          flag_BleProcessTimeChanged_Ind = 0;
          RecipeInstructionSecs_Ind = BleProcessTimeValue_Ind;

          // Send Update to BLE
          char data[50] = "";
          sprintf(data, "INDPROCESSTIME=%d", RecipeInstructionSecs_Ind);
          BLE_SendData(data);
          //
        }

        if (flag_BleProcessTimeChanged_Mag)
        {
          flag_BleProcessTimeChanged_Mag = 0;
          RecipeInstructionSecs_Mag += BleProcessTimeValue_Mag;

          // Send Update to BLE
          char data[50] = "";
          sprintf(data, "MAGPROCESSTIME=%d", RecipeInstructionSecs_Mag);
          BLE_SendData(data);
          //
        }
      }
    }

    // update timer and detecting pan playing remaining audio incrementing time according to threshold value is reached or not
    if (flag_RecipeInstructionRunning_Ind && flag_StirrerPumpScreenActive_ind == 0)
    {
      static uint16_t Last_RecipeInstructionSecs_Ind = 0, audio_count = 0;
      static uint32_t data_upload = 0;
      if (Last_RecipeInstructionSecs_Ind != RecipeInstructionSecs_Ind)
      {
        /*pan detection in first step*/
        if (cur_instruction_sel_index == 0)
        {
          if (power_count == 0)
          {
            Ind_Power = 100;
            IndController_SetPower(100);
            IndController_PowerOn(1);
          }
          if (power_count == 40)
          {
            power_count++;
            Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
            IndController_SetPower(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
          }
          else
          {
            if (power_count < 40)
            {
              power_count++;
            }
            if (power_count == 40)
            {
              if (Indcontroller_IndCurr() > 130) // value 130 is cuurent value getting from haltech
              {
                strcpy(Pan_type, "SS");
              }
              else
              {
                strcpy(Pan_type, "AL");
              }
            }
          }

          if (strcmp(struct_recipeIngredients[recipeIngredients_counts].Type_of_Pan, Pan_type) == 0)
          {
            // Debug::println("Done...");
          }
          else
          {
            Debug::println("Please change the pan");
            // delay(5000);
          }
          // }
        }
        else
        {
          power_count = 0;
        }

        Last_RecipeInstructionSecs_Ind = RecipeInstructionSecs_Ind;
        Display_PrintTimeMin(DISP_IND, RecipeInstructionSecs_Ind);
        if (millis() - data_upload >= 1000 && (AudioController_IsPlaying() == false))
        {
          data_upload = millis();
          UpdateLog(1, 1, flag_MagOn);
          Ble_livelog();
          // data_upload=millis();
        }
        if (audio_count == 0 && cur_audio_index <= 2)
        {
          if (AudioController_IsPlaying() == false)
          {
            AudioController_PlayFile_Name("I Start");
            audio_count = 1;
          }
          // IndController_SetPower(1);
        }
        else if (audio_count == 1 && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && Check_LimitandPogoPins() == 0 && cur_audio_index <= 2)
        {
          // microwave starte
          if (AudioController_IsPlaying() == false)
          {
            AudioController_PlayFile_Name("M Started");
            audio_count++;
          }
        }
        else if (cur_audio_index == 2 && AudioController_IsPlaying() == false)
        {
          if (power_count == 0)
          {
            IndController_SetPower(struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower);
            IndController_PowerOn(1);
          }
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioQ);
          cur_audio_index++;
        }
        else if (cur_audio_index == 3 && AudioController_IsPlaying() == false)
        {
          audio_count = 0;
          AudioController_PlayFile_Name(struct_recipeInstructions[cur_instruction_sel_index].audioU);
          cur_audio_index++;
        }
        // Debug::printf("Theshold: %d, Oil_Temp: %f\n", struct_recipeInstructions[cur_instruction_sel_index].Threshold, oil_temp);
        if ((struct_recipeInstructions[cur_instruction_sel_index].Threshold != 0) || (struct_recipeInstructions[cur_instruction_sel_index].Threshold != NULL))
        {
          if (oil_temp >= struct_recipeInstructions[cur_instruction_sel_index].Threshold)
          {
            if (cur_instruction_sel_index == 0)
            {
              Last_RecipeInstructionSecs_Ind = 0;
              RecipeInstructionSecs_Ind = 0;
            }
            else
            {
              IndController_PowerOn(0);
              recoverythershold = 1;
              printf("Threshold reached\n");
            }
            AudioController_PlayFile_Name("Threshold_reache");
          }
          else if ((oil_temp != struct_recipeInstructions[cur_instruction_sel_index].Threshold) && (RecipeInstructionSecs_Ind <= 5))
          {
            if (cur_instruction_sel_index == 0)
            {
              RecipeInstructionSecs_Ind += 30;
              char data[70] = "";
              sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
              Debug::println(data);
              BLE_SendData(data);
            }
          }
          else if ((oil_temp < (struct_recipeInstructions[cur_instruction_sel_index].Threshold - 10)) && recoverythershold)
          {
            Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
            IndController_SetPower(Ind_Power);
            IndController_PowerOn(1);
            recoverythershold = 0;
          }
        }
      }
    }

    if (flag_RecipeInstructionRunning_Mag && struct_recipeInstructions[cur_instruction_sel_index].lid_Open == 0 && struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime > 0 && flag_StirrerPumpScreenActive_mag == 0)
    {
      static uint16_t Last_RecipeInstructionSecs_Mag = 0;
      if (Last_RecipeInstructionSecs_Mag != RecipeInstructionSecs_Mag)
      {
        static uint32_t data_upload = 0;
        Last_RecipeInstructionSecs_Mag = RecipeInstructionSecs_Mag;
        Display_PrintTimeMin(DISP_MAG, RecipeInstructionSecs_Mag);
        if (millis() - data_upload >= 1000 && flag_RecipeInstructionRunning_Ind == 0 && (AudioController_IsPlaying() == false))
        {
          data_upload = millis();
          UpdateLog(1, 0, flag_MagOn);
          Ble_livelog();
        }
        // Debug::printf("Theshold: %d, Oil_Temp: %f\n", struct_recipeInstructions[cur_instruction_sel_index].Threshold, oil_temp);
        if ((struct_recipeInstructions[cur_instruction_sel_index].Threshold != 0) || (struct_recipeInstructions[cur_instruction_sel_index].Threshold != NULL))
        {
          if (oil_temp >= struct_recipeInstructions[cur_instruction_sel_index].Threshold)
          {
            if (cur_instruction_sel_index == 0)
            {
              Last_RecipeInstructionSecs_Mag = 0;
              RecipeInstructionSecs_Mag = 0;
            }
            else
            {
              IndController_PowerOn(0);
              recoverythershold = 1;
              printf("Threshold reached\n");
            }
            AudioController_PlayFile_Name("Threshold_reache");
          }
          else if ((oil_temp != struct_recipeInstructions[cur_instruction_sel_index].Threshold) && (RecipeInstructionSecs_Mag <= 5))
          {
            if (cur_instruction_sel_index == 0)
            {
              RecipeInstructionSecs_Mag += 30;
              char data[70] = "";
              sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
              Debug::println(data);
              BLE_SendData(data);
            }
          }
          else if ((oil_temp < (struct_recipeInstructions[cur_instruction_sel_index].Threshold - 10)) && recoverythershold)
          {
            Ind_Power = struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower;
            IndController_SetPower(Ind_Power);
            IndController_PowerOn(1);
            recoverythershold = 0;
          }
        }
      }
    }

    // loading next step
    if (last_cur_instruction_sel_index != cur_instruction_sel_index)
    {
      char data[20] = "";
      if (cur_instruction_sel_index > 0)
        cur_audio_index = 0;
      sprintf(data, "INSTR=%d,count=%d", cur_instruction_sel_index, recipeInstructions_counts);
      BLE_SendData(data);
      Debug::println(data);
      last_cur_instruction_sel_index = cur_instruction_sel_index;
      Display_PrintInstruction(DISP_MAG, cur_instruction_sel_index + 1, recipeInstructions_counts, struct_recipeInstructions[cur_instruction_sel_index].text);
      Display_PrintWeight(DISP_IND, struct_recipeInstructions[cur_instruction_sel_index].weight);
      mag_severity = 0;
      idle = 0;
      wait_time = 0;
      warm_time = 0;
      RecipeInstructionSecs_Idle = 0;
      wait_count = 0;
      if (struct_recipeInstructions[cur_instruction_sel_index].skip == 1)
      {
        flag_BleButtonPressed = 1;
      }
      LID_STATUS = struct_recipeInstructions[cur_instruction_sel_index].lid_Open;
      RecipeInstructionSecs_Ind = 0;
      RecipeInstructionSecs_Mag = 0;
      flag_RecipeInstructionCompleted_Ind = 0;
      flag_RecipeInstructionCompleted_Ind = 0;
    }
  }
}

/**
 * @brief Bake cooking mode function for the combined induction and magnetron system.
 * @details This function controls the bake cooking process, operating the induction heater
 *          at 50% power, magnetron at 100% power, and stirrer at medium speed for even heat
 *          distribution. It initializes with a 6-minute timer, which can be adjusted during
 *          operation (when not paused) using the induction (ENC_IND) and magnetron (ENC_MAG)
 *          encoders:
 *          - Each encoder tick adjusts the respective timer (QuickStartSecs_Ind or QuickStartSecs_Mag)
 *            by 10 seconds, with a range of 10 to 1200 seconds (20 minutes).
 *          - Adjustments update the display and send BLE notifications ("INDPROCESSTIME" or "MAGPROCESSTIME").
 *          The function supports pause/resume via button presses, detects lid open errors,
 *          and transitions to idle on completion or cancellation. Audio feedback includes:
 *          - Initialization: Plays "I Start" and "M Started" sequentially.
 *          - Pause: Plays "I Paused" and "M Paused".
 *          - Resume: Replays initialization audio.
 *          - Lid Error: Plays "check_food".
 *          - Completion: Plays "Bake Done".
 *          Audio playback is managed to avoid overlap, with a 90-second timeout. Display updates
 *          occur every second, and BLE notifications reflect state changes.
 * @note - Stirrer is active at medium speed; no pump is used.
 *       - Independent timer adjustments may desynchronize QuickStartSecs_Ind and QuickStartSecs_Mag.
 *       - Debug logs track timer adjustments, audio playback, and state transitions.
 * @param None
 * @return None
 */
void SM_Func_Bake()
{
  static bool bake_initialized = false;
  static uint16_t bake_secs = 360; // 6 minutes
  static unsigned long last_update = 0;
  static bool is_paused = false;
  static bool lid_error_displayed = false;
  static uint8_t cur_audio_index = 0;     // Track audio playback sequence
  static uint8_t audio_count = 0;         // Ensure one-time audio playback per event
  static unsigned long audio_timeout = 0; // Timeout for audio playback

  if (!bake_initialized)
  {
    on2cook_para.cooking_mode = MODE_BAKE;

    // Initialize bake mode
    Ind_Power = 50; // 50% induction power
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);

    Mag_Power = 100; // 100% magnetron power
    Mag_On();
    Display_SelectDisplay(DISP_IND);
    drawpowerString("50", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);
    // Start stirrer continuously
    flag_StirrerOn = 1;
    speed_stirrer = Med; // Medium speed
    strcpy(stir_mode, "MED");
    StirrerOn();

    BLE_SendData("STIRRER=ON,MED");

    bake_secs = 360; // Reset timer
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    QuickStartSecs_Ind = bake_secs;
    QuickStartSecs_Mag = bake_secs;

    bake_initialized = true;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0; // Reset audio sequence
    audio_count = 0;
    audio_timeout = 0;
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, bake_secs);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, bake_secs);
    Debug::printf("Bake mode initialized, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Play initial audio sequence
  if (!is_paused && cur_audio_index < 2 && bake_initialized)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
    Display_stirrer(1);
    Display_stirrer_mag(1);
  }

  // Check for lid open error
  if (Check_LimitandPogoPins() != MagError_OK && !is_paused)
  {
    // Pause the process
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    is_paused = true;
    if (!lid_error_displayed)
    {
      Display_PrintMenu(DISP_IND, "LID OPEN");
      Display_PrintMenu(DISP_MAG, "LID OPEN");
      BLE_SendData("BAKE=ERROR,LID_OPEN");
      lid_error_displayed = true;
      if (AudioController_IsPlaying() == false)
      {
        AudioController_PlayFile_Name("check_food"); // Lid error audio
        Debug::printf("Playing check_food audio for lid error at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
    }
    return;
  }

  // Resume when lid is closed
  if (is_paused && Check_LimitandPogoPins() == MagError_OK && lid_error_displayed)
  {
    // Resume the process
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);
    Mag_On();
    StirrerOn();
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    is_paused = false;
    lid_error_displayed = false;
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Display_PrintMenu(DISP_IND, "Bake Mode");
    Display_PrintMenu(DISP_MAG, "Bake Mode");
    Display_SelectDisplay(DISP_IND);
    drawpowerString("50", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);
    BLE_SendData("BAKE=RESUMED");
    cur_audio_index = 0; // Reset audio for resume
    audio_count = 0;
    audio_timeout = 0;
    Debug::printf("Resumed from lid error, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Update display every second if not paused
  if (!is_paused && millis() - last_update >= 1000)
  {
    on2cook_para.cooking_mode = MODE_BAKE;
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    last_update = millis();
    UpdateLog(0, 1, 1);
  }

  // Handle single button press to pause/resume
  if (flag_ButIndDet || flag_ButMagDet || flag_BleButtonPressed)
  {
    if (!is_paused)
    {
      // Pause the process
      IndController_PowerOn(0);
      Mag_Off();
      StirrerOff();
      flag_QuickStartRunning_Ind = false;
      flag_QuickStartRunning_Mag = false;
      is_paused = true;
      Display_PrintMenu(DISP_IND, "PAUSED");
      Display_PrintMenu(DISP_MAG, "PAUSED");
      BLE_SendData("BAKE=PAUSED");
      cur_audio_index = 0; // Reset audio for pause
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Bake mode paused, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    else
    {
      // Resume the process
      IndController_SetPower(Ind_Power);
      IndController_PowerOn(1);
      Mag_On();
      StirrerOn();
      flag_QuickStartRunning_Ind = true;
      flag_QuickStartRunning_Mag = true;
      is_paused = false;
      Display_PrintPower(DISP_IND, Ind_Power);
      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintPower(DISP_MAG, Mag_Power);
      Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
      Display_PrintMenu(DISP_IND, "Bake Mode");
      Display_PrintMenu(DISP_MAG, "Bake Mode");
      Display_SelectDisplay(DISP_IND);
      drawpowerString("50", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString("100", 2);
      BLE_SendData("BAKE=RESUMED");
      cur_audio_index = 0; // Reset audio for resume
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Bake mode resumed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    flag_ButIndDet = false;
    flag_ButMagDet = false;
    flag_BleButtonPressed = false;
  }

  // Play pause audio sequence
  if (is_paused && cur_audio_index < 2 && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Paused"); // Induction pause
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Paused audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Paused"); // Magnetron pause
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Paused audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Play resume audio sequence
  if (!is_paused && cur_audio_index < 2 && bake_initialized && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Handle long press to cancel
  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet)
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    on2cook_para.cooking_mode = MODE_IDLE;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    flag_ButLongPressIndDet = 0;
    flag_ButLongPressMagDet = 0;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    bake_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    BLE_SendData("BAKE=CANCEL");
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    Display_ShowMenu();
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    Debug::printf("Bake mode cancelled, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Check for completion
  if (!is_paused && (flag_QuickStartCompleted_Ind || flag_QuickStartCompleted_Mag))
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    on2cook_para.cooking_mode = MODE_IDLE;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    bake_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    AudioController_PlayFile_Name("Bake Done"); // Completion audio
    BLE_SendData("BAKE=COMPLETE");
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    Display_ShowMenu();
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    Debug::printf("Bake mode completed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }
  // Handle encoder for timer adjustment
  int16_t currentEncVal_Ind = Read_EncoderVal(ENC_IND);
  int16_t currentEncVal_Mag = Read_EncoderVal(ENC_MAG);

  // Induction timer adjustment
  if (LastEncVal_Ind != currentEncVal_Ind && flag_QuickStartRunning_Ind && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Ind - currentEncVal_Ind);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Ind > currentEncVal_Ind)
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind > timeAdjustment) ? (QuickStartSecs_Ind - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind + timeAdjustment <= 1200) ? (QuickStartSecs_Ind + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Debug::printf("Induction timer adjusted to %d seconds\n", QuickStartSecs_Ind);
    LastEncVal_Ind = currentEncVal_Ind;
  }

  // Magnetron timer adjustment
  if (LastEncVal_Mag != currentEncVal_Mag && flag_QuickStartRunning_Mag && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Mag - currentEncVal_Mag);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Mag > currentEncVal_Mag)
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag > timeAdjustment) ? (QuickStartSecs_Mag - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag + timeAdjustment <= 1200) ? (QuickStartSecs_Mag + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Debug::printf("Magnetron timer adjusted to %d seconds\n", QuickStartSecs_Mag);
    LastEncVal_Mag = currentEncVal_Mag;
  }
}
/**
 * @brief Grill cooking mode function for the combined induction and magnetron system.
 * @details This function manages the grill cooking process, running the induction heater at
 *          80% power and magnetron at 100% power for high-heat grilling. It initializes with
 *          a 3-minute timer and keeps the stirrer off for direct heat application. The function
 *          supports pause/resume via button presses, handles lid open errors, and transitions
 *          to idle upon completion or cancellation. Audio feedback is provided for key events:
 *          - Initialization: Plays "I Start" and "M Started" sequentially.
 *          - Pause: Plays "I Paused" and "M Paused".
 *          - Resume: Replays initialization audio.
 *          - Lid Error: Plays "check_food".
 *          - Completion: Plays "Grill Done".
 *          Audio playback is non-overlapping, controlled by cur_audio_index and audio_count,
 *          with a 90-second timeout. The display updates every second, and BLE notifications
 *          are sent for state changes. No timer adjustment via encoders is supported.
 * @note - Stirrer remains off, unlike bake or steam modes.
 *       - Ensure audio files match system configuration.
 *       - Debug logs assist in tracking state and audio issues.
 * @param None
 * @return None
 */
void SM_Func_Grill()
{
  static bool grill_initialized = false;
  static uint16_t grill_secs = 210; // 3 minutes
  static unsigned long last_update = 0;
  static bool is_paused = false;
  static bool lid_error_displayed = false;
  static uint8_t cur_audio_index = 0;     // Track audio playback sequence
  static uint8_t audio_count = 0;         // Ensure one-time audio playback per event
  static unsigned long audio_timeout = 0; // Timeout for audio playback4

  if (!grill_initialized)
  {
    grill_start = 1;
    on2cook_para.cooking_mode = MODE_GRILL;
    // Initialize grill mode
    Ind_Power = 40; // 80% induction power
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);

    Mag_Power = 100; // 100% magnetron power
    Mag_On();

    // Ensure stirrer is off
    flag_StirrerOn = 0;
    speed_stirrer = 0;
    strcpy(stir_mode, "OFF");
    StirrerOff();
    // Display_stirrer(0);
    //   Display_stirrer_mag(0);
    Display_SelectDisplay(DISP_IND);
    drawpowerString("40", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);

    BLE_SendData("STIRRER=OFF");

    grill_secs = 180; // Reset timer
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    QuickStartSecs_Ind = grill_secs;
    QuickStartSecs_Mag = grill_secs;

    grill_initialized = true;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0; // Reset audio sequence
    audio_count = 0;
    audio_timeout = 0;
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, grill_secs);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, grill_secs);
    Debug::printf("Grill mode initialized, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Play initial audio sequence
  if (!is_paused && cur_audio_index < 2 && grill_initialized)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
      Display_stirrer(0);
      Display_stirrer_mag(0);
    }
  }

  // Check for lid open error
  if (Check_LimitandPogoPins() != MagError_OK && !is_paused)
  {
    // Pause the process
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    Display_stirrer(0);
    Display_stirrer_mag(0);
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    is_paused = true;
    if (!lid_error_displayed)
    {
      Display_PrintMenu(DISP_IND, "LID OPEN");
      Display_PrintMenu(DISP_MAG, "LID OPEN");
      Display_SelectDisplay(DISP_IND);
      drawpowerString(" ", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString(" ", 2);
      Display_stirrer(0);
      Display_stirrer_mag(0);
      BLE_SendData("GRILL=ERROR,LID_OPEN");
      lid_error_displayed = true;
      if (AudioController_IsPlaying() == false)
      {
        AudioController_PlayFile_Name("check_food"); // Lid error audio
        Debug::printf("Playing check_food audio for lid error at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
    }
    return;
  }

  // Resume when lid is closed
  if (is_paused && Check_LimitandPogoPins() == MagError_OK && lid_error_displayed)
  {
    // Resume the process
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);
    Mag_On();
    flag_StirrerOn = 0;
    StirrerOff(); // Stirrer remains off for grill
    Display_stirrer(0);
    Display_stirrer_mag(0);
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    is_paused = false;
    lid_error_displayed = false;
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Display_PrintMenu(DISP_IND, "Grill Mode");
    Display_PrintMenu(DISP_MAG, "Grill Mode");
    Display_SelectDisplay(DISP_IND);
    drawpowerString("40", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);
    BLE_SendData("GRILL=RESUMED");
    cur_audio_index = 0; // Reset audio for resume
    audio_count = 0;
    audio_timeout = 0;
    Debug::printf("Resumed from lid error, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Update display every second if not paused
  if (!is_paused && millis() - last_update >= 1000)
  {
    on2cook_para.cooking_mode = MODE_GRILL;
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    last_update = millis();
    UpdateLog(0, true, true);
  }

  // Handle single button press to pause/resume
  if (flag_ButIndDet || flag_ButMagDet || flag_BleButtonPressed)
  {
    if (!is_paused)
    {
      // Pause the process
      IndController_PowerOn(0);
      Mag_Off();
      StirrerOff();
      Display_stirrer(0);
      Display_stirrer_mag(0);
      flag_QuickStartRunning_Ind = false;
      flag_QuickStartRunning_Mag = false;
      is_paused = true;
      Display_PrintMenu(DISP_IND, "PAUSED");
      Display_PrintMenu(DISP_MAG, "PAUSED");
      Display_SelectDisplay(DISP_IND);
      drawpowerString(" ", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString(" ", 2);
      BLE_SendData("GRILL=PAUSED");
      cur_audio_index = 0; // Reset audio for pause
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Grill mode paused, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    else
    {
      // Resume the process
      IndController_SetPower(Ind_Power);
      IndController_PowerOn(1);
      Mag_On();
      StirrerOff(); // Stirrer remains off for grill
      Display_stirrer(0);
      Display_stirrer_mag(0);
      flag_QuickStartRunning_Ind = true;
      flag_QuickStartRunning_Mag = true;
      is_paused = false;
      Display_PrintPower(DISP_IND, Ind_Power);
      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintPower(DISP_MAG, Mag_Power);
      Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
      Display_PrintMenu(DISP_IND, "Grill Mode");
      Display_PrintMenu(DISP_MAG, "Grill Mode");
      Display_SelectDisplay(DISP_IND);
      drawpowerString("40", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString("100", 2);
      BLE_SendData("GRILL=RESUMED");
      cur_audio_index = 0; // Reset audio for resume
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Grill mode resumed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    flag_ButIndDet = false;
    flag_ButMagDet = false;
    flag_BleButtonPressed = false;
  }

  // Play pause audio sequence
  if (is_paused && cur_audio_index < 2 && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Paused"); // Induction pause
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Paused audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Paused"); // Magnetron pause
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Paused audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Play resume audio sequence
  if (!is_paused && cur_audio_index < 2 && grill_initialized && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Handle long press to cancel
  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet)
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    on2cook_para.cooking_mode = MODE_IDLE;
    Display_stirrer(0);
    Display_stirrer_mag(0);
    flag_ButLongPressIndDet = false;
    flag_ButLongPressMagDet = false;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    grill_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    BLE_SendData("GRILL=CANCEL");
    grill_start = 0;
    Display_ShowMenu();
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);

    Debug::printf("Grill mode cancelled, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Check for completion
  if (!is_paused && (flag_QuickStartCompleted_Ind || flag_QuickStartCompleted_Mag))
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    on2cook_para.cooking_mode = MODE_IDLE;
    Display_stirrer(0);
    Display_stirrer_mag(0);
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    grill_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    Display_ShowMenu();
    AudioController_PlayFile_Name("Grill Done"); // Completion audio
    BLE_SendData("GRILL=COMPLETE");
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    Debug::printf("Grill mode completed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }
  // Handle encoder for timer adjustment
  int16_t currentEncVal_Ind = Read_EncoderVal(ENC_IND);
  int16_t currentEncVal_Mag = Read_EncoderVal(ENC_MAG);

  // Induction timer adjustment
  if (LastEncVal_Ind != currentEncVal_Ind && flag_QuickStartRunning_Ind && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Ind - currentEncVal_Ind);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Ind > currentEncVal_Ind)
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind > timeAdjustment) ? (QuickStartSecs_Ind - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind + timeAdjustment <= 1200) ? (QuickStartSecs_Ind + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Debug::printf("Induction timer adjusted to %d seconds\n", QuickStartSecs_Ind);
    LastEncVal_Ind = currentEncVal_Ind;
  }

  // Magnetron timer adjustment
  if (LastEncVal_Mag != currentEncVal_Mag && flag_QuickStartRunning_Mag && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Mag - currentEncVal_Mag);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Mag > currentEncVal_Mag)
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag > timeAdjustment) ? (QuickStartSecs_Mag - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag + timeAdjustment <= 1200) ? (QuickStartSecs_Mag + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Debug::printf("Magnetron timer adjusted to %d seconds\n", QuickStartSecs_Mag);
    LastEncVal_Mag = currentEncVal_Mag;
  }
}

/**
 * @brief Steam cooking mode function for the combined induction and magnetron system.
 * @details This function manages the steam cooking process, controlling the induction heater,
 *          magnetron, stirrer, and pump to generate steam. It initializes the system with
 *          predefined power settings and a default timer (typically 5 minutes). The function
 *          supports pause/resume via button presses, handles lid open errors, and transitions
 *          to idle upon completion or cancellation. Audio feedback is provided for key events:
 *          - Initialization: Plays "I Start", "M Started", and "Pump Started" sequentially.
 *          - Pause: Plays "I Paused", "M Paused", and "Pump Paused".
 *          - Resume: Replays initialization audio.
 *          - Lid Error: Plays "check_food".
 *          - Completion: Plays "Steam Done".
 *          Audio playback is non-overlapping, managed by cur_audio_index and audio_count, with
 *          a 90-second timeout to prevent hangs. The function updates the display and sends BLE
 *          notifications for state changes. No timer adjustment via encoders is supported.
 * @note - Stirrer and pump are active during operation, unlike other modes.
 *       - Ensure pump-related audio files are available if customized.
 *       - Debug logs track state transitions and audio playback for troubleshooting.
 * @param None
 * @return None
 */
void SM_Func_Steam()
{
  static bool steam_initialized = false;
  static uint16_t steam_secs = 180; // 3 minutes
  static unsigned long last_update = 0;
  static bool is_paused = false;
  static bool lid_error_displayed = false;
  static bool pump_running = false;             // Track if pump is currently running
  static unsigned long pump_start_time = 0;     // Track pump start time
  static uint16_t last_pump_trigger_secs = 181; // Track last QuickStartSecs_Ind when pump was triggered
  static uint8_t cur_audio_index = 0;           // Track audio playback sequence
  static uint8_t audio_count = 0;               // Ensure one-time audio playback per event
  static unsigned long audio_timeout = 0;       // Timeout for audio playback

  if (!steam_initialized)
  {
    on2cook_para.cooking_mode = MODE_STEAM;
    // Initialize steam mode
    Ind_Power = 70; // 70% induction power
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);

    Mag_Power = 100; // 100% magnetron power

    Mag_On();

    // Start stirrer continuously
    flag_StirrerOn = 1;
    speed_stirrer = Med; // Medium speed
    strcpy(stir_mode, "MED");
    StirrerOn();
    BLE_SendData("STIRRER=ON,MED");

    // Initialize pump state
    flag_PumpOn = 0;
    PumpOff();
    
    Display_pump(0); // Ensure pump icon is off initially
    Display_SelectDisplay(DISP_IND);
    drawpowerString("70", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);
    steam_secs = 180; // Reset timer
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    QuickStartSecs_Ind = steam_secs;
    QuickStartSecs_Mag = steam_secs;

    steam_initialized = true;
    is_paused = false;
    lid_error_displayed = false;
    pump_running = false;
    pump_start_time = 0;
    last_pump_trigger_secs = steam_secs + 1; // Allow first trigger at 150s
    cur_audio_index = 0;                     // Reset audio sequence
    audio_count = 0;
    audio_timeout = 0;
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, steam_secs);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, steam_secs);
    Debug::printf("Steam mode initialized, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Play initial audio sequence
  if (!is_paused && cur_audio_index < 2 && steam_initialized)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
    Display_stirrer(1);
    Display_stirrer_mag(1);
  }

  // Check for lid open error
  if (Check_LimitandPogoPins() != MagError_OK && !is_paused)
  {
    // Pause the process
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    PumpOff();
    flag_PumpOn = 0;
    Display_pump(0); // Turn off pump icon
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    is_paused = true;
    pump_running = false;
    pump_start_time = 0;
    if (!lid_error_displayed)
    {
      Display_PrintMenu(DISP_IND, "LID OPEN");
      Display_PrintMenu(DISP_MAG, "LID OPEN");
      BLE_SendData("STEAM=ERROR,LID_OPEN");
      lid_error_displayed = true;
      if (AudioController_IsPlaying() == false)
      {
        AudioController_PlayFile_Name("check_food"); // Lid error audio
        Debug::printf("Playing check_food audio for lid error at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
    }
    return;
  }

  // Resume when lid is closed
  if (is_paused && Check_LimitandPogoPins() == MagError_OK && lid_error_displayed)
  {
    // Resume the process
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);
    Mag_On();
    StirrerOn();
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    is_paused = false;
    lid_error_displayed = false;
    pump_running = false;
    pump_start_time = 0;
    last_pump_trigger_secs = QuickStartSecs_Ind + 1; // Allow next trigger
    Display_pump(0);                                 // Ensure pump icon is off
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Display_PrintMenu(DISP_IND, "Steam Mode");
    Display_PrintMenu(DISP_MAG, "Steam Mode");
    Display_SelectDisplay(DISP_IND);
    drawpowerString("70", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);
    BLE_SendData("STEAM=RESUMED");
    cur_audio_index = 0; // Reset audio for resume
    audio_count = 0;
    audio_timeout = 0;
    Debug::printf("Resumed from lid error, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Handle pump operation at QuickStartSecs_Ind = 150, 120, 90, 60, 30 when not paused
  if (!is_paused)
  {
    unsigned long current_time = millis();
    // Check if QuickStartSecs_Ind is at a trigger point and not previously triggered
    if (!pump_running &&
        (QuickStartSecs_Ind == 150 || QuickStartSecs_Ind == 120 || QuickStartSecs_Ind == 90 ||
         QuickStartSecs_Ind == 60 || QuickStartSecs_Ind == 30) &&
        QuickStartSecs_Ind != last_pump_trigger_secs)
    {
      // Start pump for 1 second
      PumpRunSecs = 10;
      flag_PumpOn = 1;
      Display_pump(1); // Turn on pump icon
      pump_running = true;
      pump_start_time = current_time;
      last_pump_trigger_secs = QuickStartSecs_Ind; // Record this trigger
      BLE_SendData("PUMP=ON");
      if (AudioController_IsPlaying() == false && cur_audio_index >= 2)
      {
        AudioController_PlayFile_Name("Pump Started"); // Pump start audio
        Debug::printf("Playing Pump Started audio at QuickStartSecs_Ind=%d, time=%lu ms\n", QuickStartSecs_Ind, current_time);
      }
    }
    // Check if pump has been running for 1 second
    if (pump_running && (current_time - pump_start_time >= 1000))
    {
      // Stop pump
      flag_PumpOn = 0;
      PumpOff();
      Display_pump(0); // Turn off pump icon
      pump_running = false;
      pump_start_time = 0;
      BLE_SendData("PUMP=OFF");
      Debug::printf("Pump stopped at QuickStartSecs_Ind=%d, time=%lu ms, next trigger at %d s\n",
                    QuickStartSecs_Ind, current_time, QuickStartSecs_Ind - 30 >= 30 ? QuickStartSecs_Ind - 30 : -1);
    }
  }

  // Update display every second if not paused
  if (!is_paused && millis() - last_update >= 1000)
  {
    on2cook_para.cooking_mode = MODE_STEAM;
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    last_update = millis();
    UpdateLog(0, 1, 1);
  }

  // Handle single button press to pause/resume
  if (flag_ButIndDet || flag_ButMagDet || flag_BleButtonPressed)
  {
    if (!is_paused)
    {
      // Pause the process
      IndController_PowerOn(0);
      Mag_Off();
      StirrerOff();
      PumpOff();
      flag_PumpOn = 0;
      Display_pump(0); // Turn off pump icon
      flag_QuickStartRunning_Ind = false;
      flag_QuickStartRunning_Mag = false;
      is_paused = true;
      pump_running = false;
      pump_start_time = 0;
      last_pump_trigger_secs = QuickStartSecs_Ind + 1; // Allow next trigger
      Display_PrintMenu(DISP_IND, "PAUSED");
      Display_PrintMenu(DISP_MAG, "PAUSED");
      Display_SelectDisplay(DISP_IND);
      drawpowerString(" ", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString(" ", 2);
      BLE_SendData("STEAM=PAUSED");
      cur_audio_index = 0; // Reset audio for pause
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Steam mode paused, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    else
    {
      // Resume the process
      IndController_SetPower(Ind_Power);
      IndController_PowerOn(1);
      Mag_On();
      StirrerOn();
      flag_QuickStartRunning_Ind = true;
      flag_QuickStartRunning_Mag = true;
      is_paused = false;
      pump_running = false;
      pump_start_time = 0;
      last_pump_trigger_secs = QuickStartSecs_Ind + 1; // Allow next trigger
      Display_pump(0);                                 // Ensure pump icon is off
      Display_PrintPower(DISP_IND, Ind_Power);
      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintPower(DISP_MAG, Mag_Power);
      Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
      Display_PrintMenu(DISP_IND, "Steam Mode");
      Display_PrintMenu(DISP_MAG, "Steam Mode");
      Display_SelectDisplay(DISP_IND);
      drawpowerString("70", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString("100", 2);
      BLE_SendData("STEAM=RESUMED");
      cur_audio_index = 0; // Reset audio for resume
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Steam mode resumed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    flag_ButIndDet = false;
    flag_ButMagDet = false;
    flag_BleButtonPressed = false;
  }

  // Play pause audio sequence
  if (is_paused && cur_audio_index < 2 && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Paused"); // Induction or pump pause
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing %s audio at QuickStartSecs_Ind=%d\n",
                      pump_running ? "Pump Paused" : "I Paused", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Paused"); // Magnetron pause
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Paused audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Play resume audio sequence
  if (!is_paused && cur_audio_index < 2 && steam_initialized && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Handle long press to cancel
  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet)
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    PumpOff();
    flag_PumpOn = 0;
    Display_pump(0); // Turn off pump icon
    on2cook_para.cooking_mode = MODE_IDLE;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    steam_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    pump_running = false;
    pump_start_time = 0;
    last_pump_trigger_secs = steam_secs + 1;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    flag_ButLongPressIndDet = false;
    flag_ButLongPressMagDet = false;
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    Display_ShowMenu();
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    Debug::printf("Steam mode cancelled, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Check for completion
  if (!is_paused && (flag_QuickStartCompleted_Ind || flag_QuickStartCompleted_Mag))
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    PumpOff();
    flag_PumpOn = 0;
    Display_pump(0); // Turn off pump icon
    on2cook_para.cooking_mode = MODE_IDLE;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    steam_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    pump_running = false;
    pump_start_time = 0;
    last_pump_trigger_secs = steam_secs + 1;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    Display_ShowMenu();
    AudioController_PlayFile_Name("Steam Done"); // Completion audio
    BLE_SendData("STEAM=COMPLETE");
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    Debug::printf("Steam mode completed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }
  // Handle encoder for timer adjustment
  int16_t currentEncVal_Ind = Read_EncoderVal(ENC_IND);
  int16_t currentEncVal_Mag = Read_EncoderVal(ENC_MAG);

  // Induction timer adjustment
  if (LastEncVal_Ind != currentEncVal_Ind && flag_QuickStartRunning_Ind && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Ind - currentEncVal_Ind);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Ind > currentEncVal_Ind)
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind > timeAdjustment) ? (QuickStartSecs_Ind - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind + timeAdjustment <= 1200) ? (QuickStartSecs_Ind + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Debug::printf("Induction timer adjusted to %d seconds\n", QuickStartSecs_Ind);
    LastEncVal_Ind = currentEncVal_Ind;
  }

  // Magnetron timer adjustment
  if (LastEncVal_Mag != currentEncVal_Mag && flag_QuickStartRunning_Mag && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Mag - currentEncVal_Mag);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Mag > currentEncVal_Mag)
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag > timeAdjustment) ? (QuickStartSecs_Mag - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag + timeAdjustment <= 1200) ? (QuickStartSecs_Mag + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Debug::printf("Magnetron timer adjusted to %d seconds\n", QuickStartSecs_Mag);
    LastEncVal_Mag = currentEncVal_Mag;
  }
}
/**
 * @brief Reheat cooking mode function for the combined induction and magnetron system.
 * @details This function controls the reheat process, using the induction heater at 40% power
 *          and magnetron at 100% power to warm food evenly. It initializes with a 2-minute
 *          timer and keeps the stirrer off to avoid overmixing. The function supports pause/resume
 *          via button presses, detects lid open errors, and transitions to idle on completion
 *          or cancellation. Audio feedback includes:
 *          - Initialization: Plays "I Start" and "M Started" sequentially.
 *          - Pause: Plays "I Paused" and "M Paused".
 *          - Resume: Replays initialization audio.
 *          - Lid Error: Plays "check_food".
 *          - Completion: Plays "Reheat Done".
 *          Audio playback is managed to prevent overlap, with a 90-second timeout for robustness.
 *          The display updates every second during operation, and BLE notifications reflect
 *          state changes. No timer adjustment via encoders is supported.
 * @note - Stirrer is off, similar to grill mode.
 *       - Verify audio file availability for customized systems.
 *       - Debug logs provide insights into state transitions and audio playback.
 * @param None
 * @return None
 */
void SM_Func_Reheat()
{
  static bool reheat_initialized = false;
  static uint16_t reheat_secs = 120; // 2 minutes
  static unsigned long last_update = 0;
  static bool is_paused = false;
  static bool lid_error_displayed = false;
  static uint8_t cur_audio_index = 0;     // Track audio playback sequence
  static uint8_t audio_count = 0;         // Ensure one-time audio playback per event
  static unsigned long audio_timeout = 0; // Timeout for audio playback

  if (!reheat_initialized)
  {
    // Initialize reheat mode
    on2cook_para.cooking_mode = MODE_REHEAT;
    Ind_Power = 40; // 40% induction power
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);

    Mag_Power = 100; // 100% magnetron power

    Mag_On();
    Display_SelectDisplay(DISP_IND);
    drawpowerString("40", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);
    // Ensure stirrer is off
    flag_StirrerOn = 1;
    speed_stirrer = Med;
    strcpy(stir_mode, "MED");
    StirrerOn();
    BLE_SendData("STIRRER=ON,MED");

    reheat_secs = 120; // Reset timer
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    QuickStartSecs_Ind = reheat_secs;
    QuickStartSecs_Mag = reheat_secs;

    reheat_initialized = true;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0; // Reset audio sequence
    audio_count = 0;
    audio_timeout = 0;
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, reheat_secs);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, reheat_secs);
    Debug::printf("Reheat mode initialized, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Play initial audio sequence
  if (!is_paused && cur_audio_index < 2 && reheat_initialized)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
    Display_stirrer(1);
    Display_stirrer_mag(1);
  }

  // Check for lid open error
  if (Check_LimitandPogoPins() != MagError_OK && !is_paused)
  {
    // Pause the process
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    is_paused = true;
    if (!lid_error_displayed)
    {
      Display_PrintMenu(DISP_IND, "LID OPEN");
      Display_PrintMenu(DISP_MAG, "LID OPEN");
      Display_SelectDisplay(DISP_IND);
      drawpowerString(" ", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString(" ", 2);
      BLE_SendData("REHEAT=ERROR,LID_OPEN");
      lid_error_displayed = true;
      if (AudioController_IsPlaying() == false)
      {
        AudioController_PlayFile_Name("check_food"); // Lid error audio
        Debug::printf("Playing check_food audio for lid error at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
    }
    return;
  }

  // Resume when lid is closed
  if (is_paused && Check_LimitandPogoPins() == MagError_OK && lid_error_displayed)
  {
    // Resume the process
    IndController_SetPower(Ind_Power);
    IndController_PowerOn(1);
    Mag_On();
    StirrerOn(); // Stirrer remains off for reheat
    flag_QuickStartRunning_Ind = true;
    flag_QuickStartRunning_Mag = true;
    is_paused = false;
    lid_error_displayed = false;
    Display_PrintPower(DISP_IND, Ind_Power);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintPower(DISP_MAG, Mag_Power);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Display_PrintMenu(DISP_IND, "Reheat Mode");
    Display_PrintMenu(DISP_MAG, "Reheat Mode");
    Display_SelectDisplay(DISP_IND);
    drawpowerString("40", 2);
    Display_SelectDisplay(DISP_MAG);
    drawpowerString("100", 2);
    BLE_SendData("REHEAT=RESUMED");
    cur_audio_index = 0; // Reset audio for resume
    audio_count = 0;
    audio_timeout = 0;
    Debug::printf("Resumed from lid error, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Update display every second if not paused
  if (!is_paused && millis() - last_update >= 1000)
  {
    on2cook_para.cooking_mode = MODE_REHEAT;
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    last_update = millis();
    UpdateLog(0, 1, 1);
  }

  // Handle single button press to pause/resume
  if (flag_ButIndDet || flag_ButMagDet || flag_BleButtonPressed)
  {
    if (!is_paused)
    {
      // Pause the process
      IndController_PowerOn(0);
      Mag_Off();
      StirrerOff();
      flag_QuickStartRunning_Ind = false;
      flag_QuickStartRunning_Mag = false;
      is_paused = true;
      Display_PrintMenu(DISP_IND, "PAUSED");
      Display_PrintMenu(DISP_MAG, "PAUSED");
      BLE_SendData("REHEAT=PAUSED");
      Display_SelectDisplay(DISP_IND);
      drawpowerString(" ", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString(" ", 2);
      cur_audio_index = 0; // Reset audio for pause
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Reheat mode paused, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    else
    {
      // Resume the process
      IndController_SetPower(Ind_Power);
      IndController_PowerOn(1);
      Mag_On();
      StirrerOn(); // Stirrer remains off for reheat
      flag_QuickStartRunning_Ind = true;
      flag_QuickStartRunning_Mag = true;
      is_paused = false;
      Display_PrintPower(DISP_IND, Ind_Power);
      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintPower(DISP_MAG, Mag_Power);
      Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
      Display_PrintMenu(DISP_IND, "Reheat Mode");
      Display_PrintMenu(DISP_MAG, "Reheat Mode");
      Display_SelectDisplay(DISP_IND);
      drawpowerString("40", 2);
      Display_SelectDisplay(DISP_MAG);
      drawpowerString("100", 2);
      BLE_SendData("REHEAT=RESUMED");
      cur_audio_index = 0; // Reset audio for resume
      audio_count = 0;
      audio_timeout = 0;
      Debug::printf("Reheat mode resumed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
    }
    flag_ButIndDet = false;
    flag_ButMagDet = false;
    flag_BleButtonPressed = false;
  }

  // Play pause audio sequence
  if (is_paused && cur_audio_index < 2 && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Paused"); // Induction pause
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Paused audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Paused"); // Magnetron pause
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Paused audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Play resume audio sequence
  if (!is_paused && cur_audio_index < 2 && reheat_initialized && !lid_error_displayed)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start"); // Induction start
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started"); // Magnetron start
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio at QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
      }
      cur_audio_index++;
    }
  }

  // Handle long press to cancel
  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet)
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOff();
    on2cook_para.cooking_mode = MODE_IDLE;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    reheat_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    flag_ButLongPressIndDet = false;
    flag_ButLongPressMagDet = false;
    Display_ShowMenu();
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    BLE_SendData("REHEAT=CANCEL");
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    Debug::printf("Reheat mode cancelled, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }

  // Check for completion
  if (!is_paused && (flag_QuickStartCompleted_Ind || flag_QuickStartCompleted_Mag))
  {
    IndController_PowerOn(0);
    Mag_Off();
    StirrerOn();
    on2cook_para.cooking_mode = MODE_IDLE;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    flag_QuickStartCompleted_Ind = false;
    flag_QuickStartCompleted_Mag = false;
    Log_execution.quick_run_ind = 0;
    Log_execution.quick_run_mag = 0;
    reheat_initialized = false;
    is_paused = false;
    lid_error_displayed = false;
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
    flag_DispUpdateDisable_Ind = 0;
    flag_DispUpdateDisable_Mag = 0;
    Display_ShowMenu();
    AudioController_PlayFile_Name("Reheat Done"); // Completion audio
    BLE_SendData("REHEAT=COMPLETE");
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    Debug::printf("Reheat mode completed, QuickStartSecs_Ind=%d\n", QuickStartSecs_Ind);
  }
  // Handle encoder for timer adjustment
  int16_t currentEncVal_Ind = Read_EncoderVal(ENC_IND);
  int16_t currentEncVal_Mag = Read_EncoderVal(ENC_MAG);

  // Induction timer adjustment
  if (LastEncVal_Ind != currentEncVal_Ind && flag_QuickStartRunning_Ind && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Ind - currentEncVal_Ind);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Ind > currentEncVal_Ind)
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind > timeAdjustment) ? (QuickStartSecs_Ind - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Ind = (QuickStartSecs_Ind + timeAdjustment <= 1200) ? (QuickStartSecs_Ind + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "INDPROCESSTIME=%d", QuickStartSecs_Ind);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Debug::printf("Induction timer adjusted to %d seconds\n", QuickStartSecs_Ind);
    LastEncVal_Ind = currentEncVal_Ind;
  }

  // Magnetron timer adjustment
  if (LastEncVal_Mag != currentEncVal_Mag && flag_QuickStartRunning_Mag && !is_paused)
  {
    int16_t encoderDiff = abs(LastEncVal_Mag - currentEncVal_Mag);
    uint16_t timeAdjustment = encoderDiff * 10;
    if (LastEncVal_Mag > currentEncVal_Mag)
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag > timeAdjustment) ? (QuickStartSecs_Mag - timeAdjustment) : 10;
    }
    else
    {
      QuickStartSecs_Mag = (QuickStartSecs_Mag + timeAdjustment <= 1200) ? (QuickStartSecs_Mag + timeAdjustment) : 1200;
    }
    char data[50] = "";
    sprintf(data, "MAGPROCESSTIME=%d", QuickStartSecs_Mag);
    BLE_SendData(data);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    Debug::printf("Magnetron timer adjusted to %d seconds\n", QuickStartSecs_Mag);
    LastEncVal_Mag = currentEncVal_Mag;
  }
}

void SM_Func_Test()
{
  // ===================================================================
  // Static variables - persist across calls (state machine style)
  // ===================================================================
  static bool test_initialized = false;
  static uint8_t test_phase = 0;   // 0=Lid Test, 1=Full Power, 2=Power Sweep, 3=Extended Combined
  static uint8_t test_substep = 0; // Sub-step within current phase

  static unsigned long phase_start_time = 0;
  static unsigned long last_log_time = 0;
  static unsigned long substep_start_time = 0;
  static unsigned long last_display_update = 0; // For timer display updates

  static bool is_paused = false;
  static bool lid_error_displayed = false;
  static bool pan_error_displayed = false;
  static char current_error[128] = {0};

  // Store display state before error
  static char stored_ind_menu[32] = {0};
  static char stored_mag_menu[32] = {0};
  static char stored_ind_power[8] = {0};
  static char stored_mag_power[8] = {0};
  static uint16_t stored_ind_time = 0;
  static uint16_t stored_mag_time = 0;

  // Phase 0: Lid test variables
  static uint8_t lid_cycle_count = 0;
  static bool lid_was_closed = true;
  static bool waiting_for_lid_open = false;
  static bool waiting_for_lid_close = false;
  static uint8_t lid_close_trigger_count = 0;
  static uint8_t lid_open_trigger_count = 0;
  static uint8_t lid_close_no_trigger_count = 0;
  static uint8_t lid_open_no_trigger_count = 0;

  // Phase 1: Full power test (3 minutes) - accumulator variables
  static float phase1_ind_current_sum = 0.0;
  static float phase1_mag_current_sum = 0.0;
  static float phase1_ind_voltage_sum = 0.0;
  static uint16_t phase1_sample_count = 0;

  // Phase 2: Power sweep (10%-100%, 10 sec each) - SEPARATE accumulators per power level
  static uint8_t current_power_level = 10;
  static float sweep_ind_current_sum = 0.0;
  static float sweep_ind_voltage_sum = 0.0;
  static uint16_t sweep_sample_count = 0;
  // Error tracking per power level in Phase 2
  static uint16_t phase2_error_count_per_level[10] = {0}; // For 10%, 20%, ... 100%
  static char phase2_last_error_per_level[10][64] = {0};

  // Phase 3: Extended combined test (20 minutes) - accumulator variables
  static float phase3_ind_current_sum = 0.0;
  static float phase3_mag_current_sum = 0.0;
  static float phase3_ind_voltage_sum = 0.0;
  static uint16_t phase3_sample_count = 0;

  // Test duration constants
  static const uint16_t PHASE1_DURATION = 210;      // 3 minutes full power
  static const uint16_t PHASE1_PUMP_DURATION = 14;  // Pump runs for 42 seconds
  static const uint16_t PHASE2_PUMP_DURATION = 11;  // Pump for phase 2
  static const uint16_t PHASE2_STEP_DURATION = 10;  // 10 sec per power level
  static const uint16_t PHASE3_DURATION = 1200;     // 20 minutes combined
  static const uint16_t PHASE3_PUMP_DURATION = 120; // Pump for 2 minutes

  // Audio control variables
  static uint8_t cur_audio_index = 0;
  static uint8_t audio_count = 0;
  static unsigned long audio_timeout = 0;

  // ===================================================================
  // First-time initialization
  // ===================================================================
  if (!test_initialized)
  {
    test_phase = 0;
    test_substep = 0;
    is_paused = false;
    lid_error_displayed = false;
    pan_error_displayed = false;
    memset(current_error, 0, sizeof(current_error));
    memset(stored_ind_menu, 0, sizeof(stored_ind_menu));
    memset(stored_mag_menu, 0, sizeof(stored_mag_menu));
    memset(stored_ind_power, 0, sizeof(stored_ind_power));
    memset(stored_mag_power, 0, sizeof(stored_mag_power));
    stored_ind_time = 0;
    stored_mag_time = 0;

    // Reset all phase accumulators
    lid_cycle_count = 0;
    lid_was_closed = true;
    waiting_for_lid_open = false;
    waiting_for_lid_close = false;
    lid_close_trigger_count = 0;
    lid_open_trigger_count = 0;
    lid_close_no_trigger_count = 0;
    lid_open_no_trigger_count = 0;

    phase1_ind_current_sum = 0.0;
    phase1_mag_current_sum = 0.0;
    phase1_ind_voltage_sum = 0.0;
    phase1_sample_count = 0;

    current_power_level = 10;
    sweep_ind_current_sum = 0.0;
    sweep_ind_voltage_sum = 0.0;
    sweep_sample_count = 0;
    memset(phase2_error_count_per_level, 0, sizeof(phase2_error_count_per_level));
    memset(phase2_last_error_per_level, 0, sizeof(phase2_last_error_per_level));

    phase3_ind_current_sum = 0.0;
    phase3_mag_current_sum = 0.0;
    phase3_ind_voltage_sum = 0.0;
    phase3_sample_count = 0;

    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;

    phase_start_time = millis();
    last_log_time = millis();
    last_display_update = millis();
    test_initialized = true;

    // Start Phase 0: Lid Test (5 cycles)
    IndController_PowerOn(0);
    Mag_Off();
    flag_PumpOn = 0;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;

    waiting_for_lid_open = true;

    Display_SelectDisplay(DISP_IND);
    Display_PrintMenu(DISP_IND, "LID TEST");

    Display_SelectDisplay(DISP_MAG);
    Display_PrintMenu(DISP_MAG, "Open Lid");

    BLE_SendData("TEST=START,PHASE=0,LID_TEST");
    AudioController_PlayFile_Name("I Start");
    AudioController_PlayFile_Name("openlid");

    Debug::printf("Test started - Phase 0: Lid Test (Cycle 1/5)\n");
    UpdateTestLog(0, 0, false, false, false, "Lid Test - Waiting for Open", nullptr);
  }

  // ===================================================================
  // CONTINUOUS LOGGING - Every 1 second for ALL phases (not flag dependent)
  // ===================================================================
  if (millis() - last_log_time >= 1000)
  {
    bool pump_running = (flag_PumpOn == 1);
    const char *phase_names[] = {"Lid Test", "Full Power Test", "Power Sweep", "Extended Combined Test"};

    // Log regardless of phase or flags
    UpdateTestLog(test_phase, test_substep, flag_QuickStartRunning_Ind,
                  flag_QuickStartRunning_Mag, pump_running,
                  phase_names[test_phase], nullptr);

    // Accumulate data for mean calculations (only for phases 1, 2, 3)
    if (test_phase > 0 && !is_paused)
    {
      float ind_current = Indcontroller_IndCurr() * 0.055;
      float mag_current = Mag_cur;
      float ind_voltage = Indcontroller_IndVolt() / 0.526;

      if (test_phase == 1)
      {
        phase1_ind_current_sum += ind_current;
        phase1_mag_current_sum += mag_current;
        phase1_ind_voltage_sum += ind_voltage;
        phase1_sample_count++;
      }
      else if (test_phase == 2)
      {
        sweep_ind_current_sum += ind_current;
        sweep_ind_voltage_sum += ind_voltage;
        sweep_sample_count++;
      }
      else if (test_phase == 3)
      {
        phase3_ind_current_sum += ind_current;
        phase3_mag_current_sum += mag_current;
        phase3_ind_voltage_sum += ind_voltage;
        phase3_sample_count++;
      }
    }

    last_log_time = millis();
  }

  // ===================================================================
  // Safety: Error detection and handling (PHASE-SPECIFIC)
  // ===================================================================
  bool lid_is_closed = (Check_LimitandPogoPins() == MagError_OK);
  bool error_detected = false;

  // Check for errors (only during powered phases, not during lid test)
  if (test_phase != 0 && !is_paused)
  {
    // Check lid status during powered operation
    if (!lid_is_closed)
    {
      snprintf(current_error, sizeof(current_error), "LID OPENED");
      error_detected = true;
      lid_error_displayed = true;
      pan_error_displayed = false;

      // Track error for CURRENT phase/power level only
      if (test_phase == 2)
      {
        // Phase 2: Track error for current power level
        uint8_t level_index = (current_power_level / 10) - 1; // 10% = index 0, 20% = index 1, etc.
        if (level_index < 10)
        {
          phase2_error_count_per_level[level_index]++;
          snprintf(phase2_last_error_per_level[level_index], 64, "LID OPENED at %d%%", current_power_level);
        }
      }

      // Log error immediately for this phase
      // FIX: Use flag_PumpOn directly instead of pump_running variable
      UpdateTestLog(test_phase, test_substep, flag_QuickStartRunning_Ind,
                    flag_QuickStartRunning_Mag, (flag_PumpOn == 1),
                    "ERROR", current_error);
    }
  }

  // Handle error condition - store display state and show error
  if (error_detected && !is_paused)
  {
    // Store current display state before showing error
    stored_ind_time = QuickStartSecs_Ind;
    stored_mag_time = QuickStartSecs_Mag;

    // Turn off all systems
    IndController_PowerOn(0);
    Mag_Off();
    flag_PumpOn = 0;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;
    is_paused = true;

    // Display error
    Display_SelectDisplay(DISP_IND);
    Display_PrintMenu(DISP_IND, "ERROR");
    drawpowerString(" ", 2);
    Display_PrintTimeMin(DISP_IND, 0);

    Display_SelectDisplay(DISP_MAG);
    Display_PrintMenu(DISP_MAG, current_error);
    drawpowerString(" ", 2);
    Display_PrintTimeMin(DISP_MAG, 0);

    BLE_SendData("TEST=ERROR");
    AudioController_PlayFile_Name("check_food");

    Debug::printf("Error detected in Phase %d: %s\n", test_phase, current_error);

    return;
  }

  // Resume after error cleared - restore previous display state
  if (is_paused && (lid_error_displayed) && !error_detected &&
      lid_is_closed && test_phase != 0)
  {
    is_paused = false;
    lid_error_displayed = false;
    pan_error_displayed = false;
    memset(current_error, 0, sizeof(current_error));
    phase_start_time = millis();
    substep_start_time = millis();
    last_display_update = millis();

    // Restore state based on current phase
    if (test_phase == 1)
    {
      // Restore Phase 1
      Ind_Power = 100;
      Mag_Power = 100;
      IndController_SetPower(100);
      IndController_PowerOn(1);
      Mag_On();
      flag_PumpOn = (PumpRunSecs > 0) ? 1 : 0;
      flag_QuickStartRunning_Ind = true;
      flag_QuickStartRunning_Mag = true;

      Display_SelectDisplay(DISP_IND);
      Display_PrintPower(DISP_IND, 100);
      Display_PrintMenu(DISP_IND, "3min test");
      Display_PrintTimeMin(DISP_IND, stored_ind_time);

      Display_SelectDisplay(DISP_MAG);
      drawpowerString("100", 2);
      Display_PrintPower(DISP_MAG, 100);
      Display_PrintTimeMin(DISP_MAG, stored_mag_time);
      Display_PrintMenu(DISP_MAG, "3min test");
    }
    else if (test_phase == 2)
    {
      // Restore Phase 2
      IndController_SetPower(current_power_level);
      IndController_PowerOn(1);
      Mag_Off();
      flag_PumpOn = (PumpRunSecs > 0) ? 1 : 0;
      flag_QuickStartRunning_Ind = true;

      Display_SelectDisplay(DISP_IND);
      char pwr_str[8];
      sprintf(pwr_str, "%d", current_power_level);
      drawpowerString(pwr_str, 2);
      Display_PrintPower(DISP_IND, current_power_level);
      Display_PrintTimeMin(DISP_IND, stored_ind_time);
      Display_PrintMenu(DISP_IND, "POWER TEST");

      Display_SelectDisplay(DISP_MAG);
      drawpowerString("OFF", 2);
      Display_PrintMenu(DISP_MAG, "Power test");
      Display_PrintTimeMin(DISP_MAG, stored_mag_time);
    }
    else if (test_phase == 3)
    {
      // Restore Phase 3
      Ind_Power = 100;
      Mag_Power = 100;
      IndController_SetPower(100);
      IndController_PowerOn(1);
      Mag_On();
      flag_PumpOn = (PumpRunSecs > 0) ? 1 : 0;
      flag_QuickStartRunning_Ind = true;
      flag_QuickStartRunning_Mag = true;

      Display_SelectDisplay(DISP_IND);
      Display_PrintPower(DISP_IND, 100);
      Display_PrintTimeMin(DISP_IND, stored_ind_time);
      Display_PrintMenu(DISP_IND, "20min test");

      Display_SelectDisplay(DISP_MAG);
      Display_PrintPower(DISP_MAG, 100);
      Display_PrintTimeMin(DISP_MAG, stored_mag_time);
      Display_PrintMenu(DISP_MAG, "20min test");
    }

    BLE_SendData("TEST=RESUMED");
    Debug::printf("Test resumed at phase %d\n", test_phase);

    // Reset audio sequence for resume
    cur_audio_index = 0;
    audio_count = 0;
    audio_timeout = 0;
  }

  // ===================================================================
  // Update timer display every second (for phases 1, 2, 3)
  // ===================================================================
  if (!is_paused && test_phase > 0 && millis() - last_display_update >= 1000)
  {
    Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
    Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
    last_display_update = millis();
  }

  // ===================================================================
  // Button handling: Pause/Resume and Cancel
  // ===================================================================
  if (test_phase != 0 && (flag_ButIndDet || flag_ButMagDet || flag_BleButtonPressed))
  {
    flag_ButIndDet = flag_ButMagDet = flag_BleButtonPressed = false;

    if (!is_paused && !lid_error_displayed && !pan_error_displayed)
    {
      // Pause - store display state
      stored_ind_time = QuickStartSecs_Ind;
      stored_mag_time = QuickStartSecs_Mag;

      IndController_PowerOn(0);
      Mag_Off();
      flag_PumpOn = 0;
      flag_QuickStartRunning_Ind = false;
      flag_QuickStartRunning_Mag = false;
      is_paused = true;

      Display_SelectDisplay(DISP_IND);
      Display_PrintMenu(DISP_IND, "PAUSED");
      drawpowerString(" ", 2);

      Display_SelectDisplay(DISP_MAG);
      Display_PrintMenu(DISP_MAG, "PAUSED");
      drawpowerString(" ", 2);

      BLE_SendData("TEST=PAUSED");
      Debug::printf("Test paused at phase %d\n", test_phase);

      // Reset audio for pause announcement
      cur_audio_index = 0;
      audio_count = 0;
      audio_timeout = 0;
    }
    else if (is_paused && !lid_error_displayed && !pan_error_displayed)
    {
      // Resume
      is_paused = false;
      phase_start_time = millis();
      substep_start_time = millis();
      last_display_update = millis();

      // Restore state based on current phase
      if (test_phase == 1)
      {
        Ind_Power = 100;
        Mag_Power = 100;
        IndController_SetPower(100);
        IndController_PowerOn(1);
        Mag_On();
        flag_PumpOn = (PumpRunSecs > 0) ? 1 : 0;
        flag_QuickStartRunning_Ind = true;
        flag_QuickStartRunning_Mag = true;

        Display_SelectDisplay(DISP_IND);
        Display_PrintPower(DISP_IND, 100);
        Display_PrintTimeMin(DISP_IND, stored_ind_time);
        Display_PrintMenu(DISP_IND, "3min test");

        Display_SelectDisplay(DISP_MAG);
        Display_PrintPower(DISP_MAG, 100);
        Display_PrintTimeMin(DISP_MAG, stored_mag_time);
        Display_PrintMenu(DISP_MAG, "3min test");
      }
      else if (test_phase == 2)
      {
        IndController_SetPower(current_power_level);
        IndController_PowerOn(1);
        Mag_Off();
        flag_PumpOn = (PumpRunSecs > 0) ? 1 : 0;
        flag_QuickStartRunning_Ind = true;

        Display_SelectDisplay(DISP_IND);
        char pwr_str[8];
        sprintf(pwr_str, "%d", current_power_level);
        drawpowerString(pwr_str, 2);
        Display_PrintPower(DISP_IND, current_power_level);
        Display_PrintTimeMin(DISP_IND, stored_ind_time);
        Display_PrintMenu(DISP_IND, "POWER TEST");

        Display_SelectDisplay(DISP_MAG);
        drawpowerString("OFF", 2);
        Display_PrintMenu(DISP_MAG, "Power test");
        Display_PrintTimeMin(DISP_MAG, stored_mag_time);
      }
      else if (test_phase == 3)
      {
        Ind_Power = 100;
        Mag_Power = 100;
        IndController_SetPower(100);
        IndController_PowerOn(1);
        Mag_On();
        flag_PumpOn = (PumpRunSecs > 0) ? 1 : 0;
        flag_QuickStartRunning_Ind = true;
        flag_QuickStartRunning_Mag = true;

        Display_PrintPower(DISP_IND, 100);
        Display_PrintTimeMin(DISP_IND, stored_ind_time);
        Display_PrintMenu(DISP_IND, "20min test");

        Display_PrintPower(DISP_MAG, 100);
        Display_PrintTimeMin(DISP_MAG, stored_mag_time);
        Display_PrintMenu(DISP_MAG, "20min test");
      }

      BLE_SendData("TEST=RESUMED");
      Debug::printf("Test resumed at phase %d\n", test_phase);

      // Reset audio for resume announcement
      cur_audio_index = 0;
      audio_count = 0;
      audio_timeout = 0;
    }
  }

  // Play pause audio sequence
  if (is_paused && cur_audio_index < 2 && !lid_error_displayed && !pan_error_displayed && test_phase > 0)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Paused");
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Paused audio\n");
      }
      else if (cur_audio_index == 1 && audio_count == 1 && (test_phase == 1 || test_phase == 3))
      {
        AudioController_PlayFile_Name("M Paused");
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Paused audio\n");
      }
      cur_audio_index++;
    }
  }

  // Play resume audio sequence
  if (!is_paused && cur_audio_index < 2 && test_initialized && !lid_error_displayed && !pan_error_displayed && test_phase > 0)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start");
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio\n");
      }
      else if (cur_audio_index == 1 && audio_count == 1 && (test_phase == 1 || test_phase == 3))
      {
        AudioController_PlayFile_Name("M Started");
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio\n");
      }
      cur_audio_index++;
    }
  }

  // Long press: Cancel test
  if (flag_ButLongPressIndDet || flag_ButLongPressMagDet)
  {
    flag_ButLongPressIndDet = flag_ButLongPressMagDet = false;

    IndController_PowerOn(0);
    Mag_Off();
    flag_PumpOn = 0;
    flag_QuickStartRunning_Ind = false;
    flag_QuickStartRunning_Mag = false;

    test_initialized = false;

    BLE_SendData("TEST=CANCELLED");
    on2cook_para.cooking_mode = MODE_IDLE;
    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
    flag_DispUpdateDisable_Ind = flag_DispUpdateDisable_Mag = 0;
    Display_ShowMenu();

    Debug::printf("Test cancelled at phase %d\n", test_phase);
    return;
  }

  // ===================================================================
  // PHASE 0: LID TEST (5 open/close cycles)
  // ===================================================================
  if (test_phase == 0)
  {
    bool lid_currently_closed = lid_is_closed;

    // Waiting for user to OPEN the lid
    if (waiting_for_lid_open)
    {
      if (!lid_currently_closed && lid_was_closed)
      {
        // Lid just opened
        lid_was_closed = false;
        waiting_for_lid_open = false;
        waiting_for_lid_close = true;

        if (lid_currently_closed == false) // Limit switch released
        {
          lid_open_trigger_count++;
          LogLidTestEvent(lid_cycle_count + 1, true, true);
        }
        else
        {
          lid_open_no_trigger_count++;
          LogLidTestEvent(lid_cycle_count + 1, true, false);
        }

        Display_SelectDisplay(DISP_MAG);
        Display_PrintMenu(DISP_MAG, "Close Lid");
        AudioController_PlayFile_Name("closelid");

        char buf[64];
        sprintf(buf, "TEST=LID_OPENED,CYCLE=%d/5", lid_cycle_count + 1);
        BLE_SendData(buf);
        Debug::printf("Lid opened - cycle %d/5\n", lid_cycle_count + 1);
      }
    }

    // Waiting for user to CLOSE the lid
    if (waiting_for_lid_close)
    {
      if (lid_currently_closed && !lid_was_closed)
      {
        // Lid just closed
        lid_was_closed = true;
        waiting_for_lid_close = false;
        lid_cycle_count++;

        if (lid_currently_closed == true) // Limit switch pressed
        {
          lid_close_trigger_count++;
          LogLidTestEvent(lid_cycle_count, false, true);
        }
        else
        {
          lid_close_no_trigger_count++;
          LogLidTestEvent(lid_cycle_count, false, false);
        }

        char buf[64];
        sprintf(buf, "TEST=LID_CLOSED,CYCLE=%d/5", lid_cycle_count);
        BLE_SendData(buf);
        Debug::printf("Lid closed - cycle %d/5 completed\n", lid_cycle_count);

        if (lid_cycle_count >= 5)
        {
          // Lid test complete - show summary and move to Phase 1
          Display_PrintMenu(DISP_IND, "Lid Test OK");
          Display_PrintMenu(DISP_MAG, "Lid Test OK");

          // Log lid test summary
          LogLidTestSummary(lid_close_trigger_count, lid_close_no_trigger_count,
                            lid_open_trigger_count, lid_open_no_trigger_count);

          BLE_SendData("TEST=LID_TEST_COMPLETE");
          AudioController_PlayFile_Name("Reheat Done");
          Debug::printf("Lid test completed - Summary: Close Triggered=%d, Open Released=%d\n",
                        lid_close_trigger_count, lid_open_trigger_count);

          delay(2000);

          // Log phase change
          UpdateTestLog(0, 0, false, false, false, "Phase 0 Complete - Moving to Phase 1", nullptr);

          // Move to Phase 1: Full Power Test
          test_phase = 1;
          test_substep = 0;
          phase_start_time = millis();
          substep_start_time = millis();
          last_display_update = millis();

          // Start ALL THREE simultaneously: IND + MAG + PUMP
          Ind_Power = 100;
          Mag_Power = 100;
          IndController_SetPower(100);
          IndController_PowerOn(1);
          Mag_On();

          flag_PumpOn = 1;
          PumpRunSecs = PHASE1_PUMP_DURATION;
          QuickStartSecs_Ind = PHASE1_DURATION;
          QuickStartSecs_Mag = PHASE1_DURATION;
          flag_QuickStartRunning_Ind = true;
          flag_QuickStartRunning_Mag = true;

          // Reset audio for phase 1
          cur_audio_index = 0;
          audio_count = 0;
          audio_timeout = 0;

          // Log phase 1 header
          LogPhaseHeader(1, "Full Power Test", 100, 100);

          Display_SelectDisplay(DISP_IND);
          drawpowerString("100", 2);
          Display_PrintPower(DISP_IND, 100);
          Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
          Display_PrintMenu(DISP_IND, "3min test");

          Display_SelectDisplay(DISP_MAG);
          drawpowerString("100", 2);
          Display_PrintPower(DISP_MAG, 100);
          Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
          Display_PrintMenu(DISP_MAG, "3min test");

          BLE_SendData("TEST=PHASE=1,FULL_POWER,IND=100,MAG=100");
          Debug::printf("Phase 1 started: Full Power Test (3 minutes)\n");
        }
        else
        {
          // Continue to next cycle
          waiting_for_lid_open = true;

          Display_SelectDisplay(DISP_IND);
          Display_PrintMenu(DISP_IND, "Lid test");

          Display_SelectDisplay(DISP_MAG);
          Display_PrintMenu(DISP_MAG, "Open Lid");

          AudioController_PlayFile_Name("openlid");

          char buf[64];
          sprintf(buf, "TEST=NEXT_CYCLE,CYCLE=%d/5", lid_cycle_count + 1);
          BLE_SendData(buf);
        }
      }
    }
    return; // Stay in Phase 0
  }

  // ===================================================================
  // Play initial audio for powered phases (Phase 1 and 3)
  // ===================================================================
  if (!is_paused && (test_phase == 1 || test_phase == 3) && cur_audio_index < 2)
  {
    if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
    {
      if (cur_audio_index == 0 && audio_count == 0)
      {
        AudioController_PlayFile_Name("I Start");
        audio_count = 1;
        audio_timeout = millis();
        Debug::printf("Playing I Start audio for phase %d\n", test_phase);
      }
      else if (cur_audio_index == 1 && audio_count == 1)
      {
        AudioController_PlayFile_Name("M Started");
        audio_count = 2;
        audio_timeout = millis();
        Debug::printf("Playing M Started audio for phase %d\n", test_phase);
      }
      cur_audio_index++;
    }
  }

  // ===================================================================
  // PHASE 1: FULL POWER TEST (IND 100% + MAG 100% for 3 minutes)
  // ===================================================================
  if (test_phase == 1)
  {
    if (is_paused)
      return;

    // Check if phase is complete
    bool phase_complete = (QuickStartSecs_Ind == 0 || QuickStartSecs_Mag == 0 ||
                           flag_QuickStartCompleted_Ind || flag_QuickStartCompleted_Mag);

    if (phase_complete)
    {
      // Phase 1 complete - calculate and log mean values
      IndController_PowerOn(0);
      Mag_Off();
      flag_PumpOn = 0;
      flag_QuickStartRunning_Ind = false;
      flag_QuickStartRunning_Mag = false;

      float mean_ind_current = (phase1_sample_count > 0) ? (phase1_ind_current_sum / phase1_sample_count) : 0.0;
      float mean_mag_current = (phase1_sample_count > 0) ? (phase1_mag_current_sum / phase1_sample_count) : 0.0;
      float mean_ind_voltage = (phase1_sample_count > 0) ? (phase1_ind_voltage_sum / phase1_sample_count) : 0.0;

      LogPhaseSummary(1, "Full Power Test", mean_ind_current, mean_mag_current,
                      mean_ind_voltage, PHASE1_DURATION, 100, 0, nullptr);

      Debug::printf("Phase 1 Complete - Mean: IND Current=%.3fA, MAG Current=%.3fA, Voltage=%.3fV\n",
                    mean_ind_current, mean_mag_current, mean_ind_voltage);

      Display_PrintMenu(DISP_IND, "Phase 1 Done");
      Display_PrintMenu(DISP_MAG, "Phase 1 Done");
      BLE_SendData("TEST=PHASE=1,COMPLETE");
      AudioController_PlayFile_Name("Beep");

      delay(2000);

      // Log phase change
      UpdateTestLog(1, 0, false, false, false, "Phase 1 Complete - Moving to Phase 2", nullptr);

      // Move to Phase 2: Power Sweep Test
      test_phase = 2;
      test_substep = 0;
      current_power_level = 10;
      sweep_ind_current_sum = 0.0;
      sweep_ind_voltage_sum = 0.0;
      sweep_sample_count = 0;

      // Start pump for 12 seconds
      flag_PumpOn = 1;
      PumpRunSecs = PHASE2_PUMP_DURATION;

      // Start induction at 10%
      Ind_Power = 10;
      Mag_Off();
      IndController_SetPower(10);
      IndController_PowerOn(1);

      QuickStartSecs_Ind = PHASE2_STEP_DURATION;
      QuickStartSecs_Mag = 0;
      flag_QuickStartRunning_Ind = true;
      phase_start_time = millis();
      substep_start_time = millis();
      last_display_update = millis();

      // Reset audio for phase 2
      cur_audio_index = 0;
      audio_count = 0;
      audio_timeout = 0;

      // Log phase 2 header
      LogPhaseHeader(2, "Power Sweep Test - 10%", 10, 0);

      Display_SelectDisplay(DISP_IND);
      drawpowerString("10", 2);
      Display_PrintPower(DISP_IND, 10);
      Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
      Display_PrintMenu(DISP_IND, "Power test");

      Display_SelectDisplay(DISP_MAG);
      drawpowerString("OFF", 2);
      Display_PrintMenu(DISP_MAG, "Power test");
      Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);

      BLE_SendData("TEST=PHASE=2,POWER_SWEEP,START=10%");
      AudioController_PlayFile_Name("I Start");
      Debug::printf("Phase 2 started: Power Sweep at 10%%\n");
    }
    return;
  }

  // ===================================================================
  // PHASE 2: POWER SWEEP (10%-100%, 10 seconds each level)
  // ===================================================================
  if (test_phase == 2)
  {
    if (is_paused)
      return;

    // Play audio for phase 2 start
    if (cur_audio_index < 1 && !is_paused)
    {
      if (AudioController_IsPlaying() == false || (millis() - audio_timeout >= 90000))
      {
        if (cur_audio_index == 0 && audio_count == 0)
        {
          AudioController_PlayFile_Name("I Start");
          audio_count = 1;
          audio_timeout = millis();
          Debug::printf("Playing I Start audio for phase 2\n");
        }
        cur_audio_index++;
      }
    }

    // Check if current power step is complete
    bool step_complete = (QuickStartSecs_Ind == 0 || flag_QuickStartCompleted_Ind);

    if (step_complete)
    {
      // Log mean for current power level
      float mean_ind_current = (sweep_sample_count > 0) ? (sweep_ind_current_sum / sweep_sample_count) : 0.0;
      float mean_ind_voltage = (sweep_sample_count > 0) ? (sweep_ind_voltage_sum / sweep_sample_count) : 0.0;

      // Get error count for THIS power level only
      uint8_t level_index = (current_power_level / 10) - 1;
      uint16_t error_count_this_level = 0;
      char *error_msg_this_level = nullptr;

      if (level_index < 10)
      {
        error_count_this_level = phase2_error_count_per_level[level_index];
        if (error_count_this_level > 0 && strlen(phase2_last_error_per_level[level_index]) > 0)
        {
          error_msg_this_level = phase2_last_error_per_level[level_index];
        }
      }

      LogPhaseSummary(2, "Power Sweep", mean_ind_current, 0.0, mean_ind_voltage,
                      PHASE2_STEP_DURATION, current_power_level,
                      error_count_this_level, error_msg_this_level);

      Debug::printf("Power Level %d%% Complete - Mean: IND Current=%.3fA, Voltage=%.3fV, Errors=%d\n",
                    current_power_level, mean_ind_current, mean_ind_voltage, error_count_this_level);

      // Move to next power level
      current_power_level += 10;

      if (current_power_level > 100)
      {
        // Power sweep complete - move to Phase 3
        IndController_PowerOn(0);
        flag_QuickStartRunning_Ind = false;

        Display_PrintMenu(DISP_IND, "Phase 2 Done");
        Display_PrintMenu(DISP_MAG, "Phase 2 Done");
        BLE_SendData("TEST=PHASE=2,COMPLETE");
        AudioController_PlayFile_Name("Beep");

        Debug::printf("Phase 2 Complete: Power Sweep finished\n");

        delay(2000);

        // Log phase change
        UpdateTestLog(2, 0, false, false, false, "Phase 2 Complete - Moving to Phase 3", nullptr);

        // Move to Phase 3: Extended Combined Test (20 minutes)
        test_phase = 3;
        test_substep = 0;
        phase3_ind_current_sum = 0.0;
        phase3_mag_current_sum = 0.0;
        phase3_ind_voltage_sum = 0.0;
        phase3_sample_count = 0;

        // Start ALL THREE simultaneously: IND 100% + MAG 100% + PUMP
        Ind_Power = 100;
        Mag_Power = 100;
        IndController_SetPower(100);
        IndController_PowerOn(1);
        Mag_On();

        flag_PumpOn = 1;
        PumpRunSecs = PHASE3_PUMP_DURATION;
        QuickStartSecs_Ind = PHASE3_DURATION;
        QuickStartSecs_Mag = PHASE3_DURATION;
        flag_QuickStartRunning_Ind = true;
        flag_QuickStartRunning_Mag = true;
        phase_start_time = millis();
        last_display_update = millis();

        // Reset audio for phase 3
        cur_audio_index = 0;
        audio_count = 0;
        audio_timeout = 0;

        // Log phase 3 header
        LogPhaseHeader(3, "Extended Combined Test", 100, 100);

        Display_SelectDisplay(DISP_IND);
        drawpowerString("100", 2);
        Display_PrintPower(DISP_IND, 100);
        Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
        Display_PrintMenu(DISP_IND, "20min test");

        Display_SelectDisplay(DISP_MAG);
        drawpowerString("100", 2);
        Display_PrintPower(DISP_MAG, 100);
        Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
        Display_PrintMenu(DISP_MAG, "20min test");

        BLE_SendData("TEST=PHASE=3,EXTENDED_COMBINED,IND=100,MAG=100");
        Debug::printf("Phase 3 started: Extended Combined Test (20 minutes)\n");
      }
      else
      {
        // Continue to next power level
        sweep_ind_current_sum = 0.0;
        sweep_ind_voltage_sum = 0.0;
        sweep_sample_count = 0;

        Ind_Power = current_power_level;
        IndController_SetPower(current_power_level);
        IndController_PowerOn(1);

        QuickStartSecs_Ind = PHASE2_STEP_DURATION;
        flag_QuickStartRunning_Ind = true;
        substep_start_time = millis();
        last_display_update = millis();

        // Log sub-phase change
        char sub_phase_msg[64];
        sprintf(sub_phase_msg, "Power Sweep - Now testing %d%%", current_power_level);
        UpdateTestLog(2, current_power_level / 10, flag_QuickStartRunning_Ind, false,
                      (flag_PumpOn == 1), sub_phase_msg, nullptr);

        // Log new power level header
        char power_level_name[64];
        sprintf(power_level_name, "Power Sweep Test - %d%%", current_power_level);
        LogPhaseHeader(2, power_level_name, current_power_level, 0);

        Display_SelectDisplay(DISP_IND);
        char pwr_str[8];
        sprintf(pwr_str, "%d", current_power_level);
        drawpowerString(pwr_str, 2);
        Display_PrintPower(DISP_IND, current_power_level);
        Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
        Display_PrintMenu(DISP_IND, "POWER TEST");

        char ble[64];
        sprintf(ble, "TEST=PHASE=2,POWER=%d%%", current_power_level);
        BLE_SendData(ble);
        Debug::printf("Power Sweep: Testing at %d%%\n", current_power_level);
      }
    }
    return;
  }

  // ===================================================================
  // PHASE 3: EXTENDED COMBINED TEST (IND 100% + MAG 100% for 20 minutes)
  // ===================================================================
  if (test_phase == 3)
  {
    if (is_paused)
      return;

    // Check if phase is complete
    bool phase_complete = (QuickStartSecs_Ind == 0 || QuickStartSecs_Mag == 0 ||
                           flag_QuickStartCompleted_Ind || flag_QuickStartCompleted_Mag);

    if (phase_complete)
    {
      // Phase 3 complete - calculate and log mean values
      IndController_PowerOn(0);
      Mag_Off();
      flag_PumpOn = 0;
      flag_QuickStartRunning_Ind = false;
      flag_QuickStartRunning_Mag = false;

      float mean_ind_current = (phase3_sample_count > 0) ? (phase3_ind_current_sum / phase3_sample_count) : 0.0;
      float mean_mag_current = (phase3_sample_count > 0) ? (phase3_mag_current_sum / phase3_sample_count) : 0.0;
      float mean_ind_voltage = (phase3_sample_count > 0) ? (phase3_ind_voltage_sum / phase3_sample_count) : 0.0;

      LogPhaseSummary(3, "Extended Combined Test", mean_ind_current, mean_mag_current,
                      mean_ind_voltage, PHASE3_DURATION, 100, 0, nullptr);

      Debug::printf("Phase 3 Complete - Mean: IND Current=%.3fA, MAG Current=%.3fA, Voltage=%.3fV\n",
                    mean_ind_current, mean_mag_current, mean_ind_voltage);

      // ALL TESTS COMPLETE
      test_initialized = false;

      Display_PrintMenu(DISP_IND, "Test Complete");
      Display_PrintMenu(DISP_MAG, "Test Complete");
      BLE_SendData("TEST=ALL_PHASES_COMPLETE");
      AudioController_PlayFile_Name("Reheat Done");

      Debug::printf("===== ALL TESTS COMPLETED SUCCESSFULLY =====\n");

      delay(3000);

      // Return to idle state
      statMachine_Ind.transitionTo(sm_ind_idle);
      statMachine_Mag.transitionTo(sm_mag_idle);
      flag_DispUpdateDisable_Ind = flag_DispUpdateDisable_Mag = 0;
      Display_ShowMenu();
    }
    return;
  }
}
void SM_Func_PreThreshold()
{
  static unsigned long audio_timeout = 0;
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Mag_cur = 0;
  flag_StirrerOn = 0;
  speed_stirrer = 0;
  ledcWrite(Channel, 0);
  ledcWrite(Channel1, 0);
  dispstirrer = 0;
  stir_stop = 1;

  // Stop pump
  flag_PumpOn = 0;
  ledcWrite(Channel2, 0);
  ledcWrite(Channel3, 0);

  // Stop purge
  flag_PurgeOn = 0;
  PumpRunSecs_purge = 0;
  Mag_Off();
  IndController_PowerOn(0);

  // Stop all cooking operations
  flag_RecipeInstructionRunning_Ind = false;
  flag_RecipeInstructionRunning_Mag = false;
  flag_QuickStartRunning_Ind = false;
  flag_QuickStartRunning_Mag = false;
  flag_FryStartRunning_Ind = false;
  flag_FryStartRunning_Mag = false;

  // Reset timers
  RecipeInstructionSecs_Ind = 0;
  RecipeInstructionSecs_Mag = 0;
  QuickStartSecs_Ind = 0;
  QuickStartSecs_Mag = 0;

  // Turn off power
  Ind_Power = 0;
  Mag_Power = 0;
  drawMultiLineString(DISP_IND, "", "Mode", "Recovery");
  drawMultiLineString(DISP_MAG, "", "Mode", "Recovery");

  // Send notification to BLE
  BLE_SendData("THERMAL_PROTECTION=ON");

  Debug::println("THERMAL PROTECTION ACTIVATED - All operations stopped");

  // Check if we're resuming from NVS or starting fresh
  // Only reset cooldown time if it's NOT already set (i.e., not resuming)
  if (THERMAL_COOLDOWN_TIME == 0)
  {
    THERMAL_COOLDOWN_TIME = 900; // 15 minutes = 900 seconds
    Debug::println("Starting NEW thermal protection cycle");
  }
  else
  {
    Debug::printf("RESUMING thermal protection with %d seconds remaining\n", THERMAL_COOLDOWN_TIME);
  }

  // Save initial state to NVS
  ThermalProtectionState state;
  state.isActive = true;
  state.remainingTime = THERMAL_COOLDOWN_TIME;
  Nvs_ThermalProtectionHandler(state, true);

  Display_PrintTimeMin(DISP_MAG, THERMAL_COOLDOWN_TIME);
  Display_PrintTimeMin(DISP_IND, THERMAL_COOLDOWN_TIME);
  statMachine_Ind.transitionTo(sm_ind_threshold);
  statMachine_Mag.transitionTo(sm_mag_threshold);
}
void SM_Func_Threshold()
{
  thermalProtection_StartTime = true;
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  IndController_PowerOn(0);
  Mag_Off();

  Display_PrintTimeMin(DISP_MAG, THERMAL_COOLDOWN_TIME);
  Display_PrintTimeMin(DISP_IND, THERMAL_COOLDOWN_TIME);

  if (thermalProtection_StartTime_completed)
  {
    thermalProtection_StartTime_completed = 0;
    thermalProtection_StartTime = 0;
    flag_ThermalProtection = 0;

    // Clear NVS when recovery is complete
    ThermalProtectionState state;
    state.isActive = false;
    state.remainingTime = 0;
    Nvs_ThermalProtectionHandler(state, true);

    Debug::println("THERMAL PROTECTION RECOVERY COMPLETED");
    BLE_SendData("THERMAL_PROTECTION=OFF");

    statMachine_Ind.transitionTo(sm_ind_idle);
    statMachine_Mag.transitionTo(sm_mag_idle);
  }
}

/*
 This DisplayFunc_QuickStart_Ind() function is starting induction
 transist induction prequickstart() function
 */
void DisplayFunc_QuickStart_Ind()
{
  // Disable Auto Update from Menu Lib
  AudioController_PlayFile_Name("I Start");
  flag_DispUpdateDisable_Ind = 1;
  QuickStartSecs_Ind = 240;
  Display_PrintPower(DISP_IND, Ind_Power);
  Display_PrintTimeMin(DISP_IND, QuickStartSecs_Ind);
  Ind_Power = 100;
  Display_PrintPower(DISP_IND, Ind_Power);
  flag_QuickStartInd_PowerOrTime = 1;
  Debug::println("IND quickstart");
  IndController_SetPower(100);
  IndController_PowerOn(1);
  Debug::println("IND quickstart");
  flag_QuickStartRunning_Ind = 1;
  BLE_SendData("INDQUICKSTART=START");
  char data[50] = "";
  sprintf(data, "INDPOWER=%d", Ind_Power);
  BLE_SendData(data);
  statMachine_Ind.transitionTo(sm_ind_prequickstart);
}

/*
This DisplayFunc_QuickStart_Mag() function
transist magnetron  prequickstart() function
*/
void DisplayFunc_QuickStart_Mag()
{
  // Disable Auto Update from Menu Lib
  flag_DispUpdateDisable_Mag = 1;
  QuickStartSecs_Mag = 240;
  Mag_Power = 100;
  Display_PrintTimeMin(DISP_MAG, QuickStartSecs_Mag);
  magon_first = 0;
  ontime_counter = 0;
  offtime_counter = 0;
  Debug::println("mag quickstart");
  BLE_SendData("MAGQUICKSTART=START");
  flag_QuickStartRunning_Mag = 1;
  Debug::println("mag quickstart");
  statMachine_Mag.transitionTo(sm_mag_prequickstart);
}

void DisplayFunc_Back_Ind()
{
  flag_DisplayFunc_Back_Ind = 1;
}

void DisplayFunc_Back_Mag_del()
{
  flag_DisplayFunc_Back_Mag_del = 1;
}

void DisplayFunc_Back_Mag()
{
  flag_DisplayFunc_Back_Mag = 1;
}

/*
Below function execute on pressing on FRY option on
display this function transist to FRY function
*/
void DisplayFunc_Fry_Ind()
{
  // Disable Auto Update from Menu Lib
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;

  flag_FryselfromInd = 1;
  flag_FryselfromMag = 0;
  recoverythershold = 0;
  flag_FryInMode = 1;
  Threshold_temp_fry = 180;
  Log_execution.Fry_mode = 1;
  Quickfrymode = 0;
  update_data = 0;
  magon_first = 0;
  flag_FryStartRunning_Ind = 1;
  Ind_Power = 100;
  IndController_SetPower(100);
  IndController_PowerOn(1);
  AudioController_PlayFile_Name("I Start");
  Debug::println("Enter Fry Mode");
  fry_lid_close = 0;
  BLE_SendData("FRYQUICKSTART=START");
  Display_PrintFry(DISP_MAG, " Set time", "Microwave");
  statMachine_Ind.transitionTo(sm_ind_fry);
}

void DisplayFunc_Fry_Mag()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;

  cur_recipe_sel_index = 0;
  flag_FryselfromInd = 0;
  flag_FryselfromMag = 1;
  recoverythershold = 0;
  flag_FryInMode = 1;
  Threshold_temp_fry = 180;
  Log_execution.Fry_mode = 1;
  Quickfrymode = 0;
  update_data = 0;
  magon_first = 0;
  flag_FryStartRunning_Ind = 1;
  Ind_Power = 100;
  IndController_SetPower(100);
  IndController_PowerOn(1);
  AudioController_PlayFile_Name("I Start");
  BLE_SendData("FRYQUICKSTART=START");

  Display_PrintFry(DISP_MAG, " Set time", "Microwave");
  statMachine_Mag.transitionTo(sm_mag_fry);
}
/*
Below function execute on pressing on food option on
display this function transist to Recipe selection function
*/
void DisplayFunc_Volume_Ind()
{
  flag_DispUpdateDisable_Ind = 1;
  int16_t currentVolume = Nvs_VolumeHandler(0, false);
  Display_PrintVolume(DISP_IND, currentVolume);
  flag_volume = 1;
  statMachine_Ind.transitionTo(sm_ind_volume);
}
void DisplayFunc_Volume_Mag()
{
  Debug::println("Volume");
  flag_DispUpdateDisable_Mag = 1;
  int16_t currentVolume = Nvs_VolumeHandler(0, false); // Fetch the stored volume from NVS
  Display_PrintVolume(DISP_MAG, currentVolume);        // Use the stored volume value
  flag_volume = 1;
  statMachine_Mag.transitionTo(sm_mag_volume);
}
/*Version Number*/
void DisplayFunc_Info_Ind()
{
  flag_DispUpdateDisable_Ind = 1;
  Display_PrintFirmwareVersion(DISP_IND);
  statMachine_Ind.transitionTo(sm_ind_info);
}
void DisplayFunc_Info_Mag()
{
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintFirmwareVersion(DISP_MAG);
  statMachine_Mag.transitionTo(sm_mag_info);
}
void DisplayFunc_Recipe_Ind()
{
  // statMachine_Ind.transitionTo(sm_ind_recipesel);

  // Disable Auto Update from Menu Lib
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;

  cur_recipe_sel_index = 0;

  flag_RecipeSelfromInd = 1;
  flag_RecipeSelfromMag = 0;

  flag_RecipeInMode = 1;
  Log_execution.recipe_mode = 1;
  statMachine_Ind.transitionTo(sm_ind_recipesel);
}
/*
Below function execute on pressing on food option on
display this function transist to Recipe selection function
*/
void DisplayFunc_Recipe_Mag()
{
  // statMachine_Ind.transitionTo(sm_ind_recipesel);

  // Disable Auto Update from Menu Lib
  flag_DispUpdateDisable_Mag = 1;
  flag_DispUpdateDisable_Ind = 1;

  cur_recipe_sel_index = 0;

  flag_RecipeSelfromInd = 0;
  flag_RecipeSelfromMag = 1;

  flag_RecipeInMode = 1;
  Debug::println("transition");
  Log_execution.recipe_mode = 1;
  statMachine_Mag.transitionTo(sm_mag_recipesel);
}
void DisplayFunc_Bake_Ind()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Bake Mode");
  Display_PrintMenu(DISP_MAG, "Bake Mode");
  Log_execution.quick_run_ind = 1;
  statMachine_Ind.transitionTo(sm_ind_bake);
  statMachine_Mag.transitionTo(sm_mag_bake);
  BLE_SendData("BAKE=START");
}

void DisplayFunc_Bake_Mag()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Bake Mode");
  Display_PrintMenu(DISP_MAG, "Bake Mode");
  Log_execution.quick_run_mag = 1;
  statMachine_Mag.transitionTo(sm_mag_bake);
  statMachine_Ind.transitionTo(sm_ind_bake);
  BLE_SendData("BAKE=START");
}
void DisplayFunc_Grill_Ind()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Grill Mode");
  Display_PrintMenu(DISP_MAG, "Grill Mode");
  Log_execution.quick_run_ind = 1;
  statMachine_Ind.transitionTo(sm_ind_grill);
  statMachine_Mag.transitionTo(sm_mag_grill);
  BLE_SendData("GRILL=START");
}

void DisplayFunc_Grill_Mag()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Grill Mode");
  Display_PrintMenu(DISP_MAG, "Grill Mode");
  Log_execution.quick_run_mag = 1;
  statMachine_Ind.transitionTo(sm_ind_grill);
  statMachine_Mag.transitionTo(sm_mag_grill);
  BLE_SendData("GRILL=START");
}
void DisplayFunc_Steam_Ind()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Steam Mode");
  Display_PrintMenu(DISP_MAG, "Steam Mode");
  Log_execution.quick_run_ind = 1;
  statMachine_Ind.transitionTo(sm_ind_steam);
  statMachine_Mag.transitionTo(sm_mag_steam);
  BLE_SendData("STEAM=START");
}

void DisplayFunc_Steam_Mag()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Steam Mode");
  Display_PrintMenu(DISP_MAG, "Steam Mode");
  Log_execution.quick_run_mag = 1;
  statMachine_Mag.transitionTo(sm_mag_steam);
  statMachine_Ind.transitionTo(sm_ind_steam);
  BLE_SendData("STEAM=START");
}
void DisplayFunc_Reheat_Ind()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Reheat Mode");
  Display_PrintMenu(DISP_MAG, "Reheat Mode");
  Log_execution.quick_run_ind = 1;
  statMachine_Ind.transitionTo(sm_ind_Reheat);
  statMachine_Mag.transitionTo(sm_mag_Reheat);
  BLE_SendData("REHEAT=START");
}
void DisplayFunc_Reheat_Mag()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "Reheat Mode");
  Display_PrintMenu(DISP_MAG, "Reheat Mode");
  Log_execution.quick_run_mag = 1;
  BLE_SendData("REHEAT=START");
  statMachine_Mag.transitionTo(sm_mag_Reheat);
  statMachine_Ind.transitionTo(sm_ind_Reheat);
}
void DisplayFunc_Test_Mag()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  Display_PrintMenu(DISP_IND, "TEST Mode");
  Display_PrintMenu(DISP_MAG, "TEST Mode");
  Log_execution.quick_run_mag = 1;
  BLE_SendData("TEST=START");
  statMachine_Mag.transitionTo(sm_mag_test);
  statMachine_Ind.transitionTo(sm_ind_test);
}
void DisplayFunc_Test_Ind()
{
  flag_DispUpdateDisable_Ind = 1;
  flag_DispUpdateDisable_Mag = 1;
  test_run = 0;
  Display_PrintMenu(DISP_IND, "TEST Mode");
  Display_PrintMenu(DISP_MAG, "TEST Mode");
  Log_execution.quick_run_ind = 1;
  BLE_SendData("TEST=START");
  statMachine_Mag.transitionTo(sm_mag_test);
  statMachine_Ind.transitionTo(sm_ind_test);
}
void Check_Directories()
{
  if (useSDCard)
  {
    if (!SD_MMC.exists("/recipe"))
      SD_MMC.mkdir("/recipe");

    if (!SD_MMC.exists("/audio"))
      SD_MMC.mkdir("/audio");

    if (!SD_MMC.exists("/log"))
      SD_MMC.mkdir("/log");
  }
  else
  {
    // SPIFFS has virtual folders. Opening /recipe/file.txt is enough.
    // This marker only helps keep the /recipe prefix visible during listing.
    if (!SPIFFS.exists("/recipe/.keep"))
    {
      File f = SPIFFS.open("/recipe/.keep", FILE_WRITE);
      if (f) f.close();
    }

    if (!SPIFFS.exists("/audio/.keep"))
    {
      File f = SPIFFS.open("/audio/.keep", FILE_WRITE);
      if (f) f.close();
    }
  }
}
void Delete_AllRecipes()
{
  if (useSDCard)
  {
    File root = SD_MMC.open("/recipe");
    if (!root) return;

    while (true)
    {
      File file = root.openNextFile();
      if (!file) break;

      if (!file.isDirectory())
      {
        String filePath = String(file.name());
        if (!filePath.startsWith("/"))
          filePath = "/recipe/" + filePath;
        file.close();
        SD_MMC.remove(filePath.c_str());
      }
      else
      {
        file.close();
      }
    }
    root.close();
  }
  else
  {
    File root = SPIFFS.open("/");
    if (!root) return;

    while (true)
    {
      File file = root.openNextFile();
      if (!file) break;

      String filePath = String(file.name());
      bool isRecipeTxt = filePath.startsWith("/recipe/") && filePath.endsWith(".txt");
      file.close();

      if (isRecipeTxt)
        SPIFFS.remove(filePath.c_str());
    }
    root.close();
  }

  recipefiles_count = 0;
  Serial.println("All recipes deleted.");
}
static String NormalizeRecipeNameForStorage(const char *recipeName)
{
  String name = String(recipeName ? recipeName : "");
  name.trim();

  if (name.startsWith("/recipe/"))
  {
    name = name.substring(8);
  }

  if (name.endsWith(".txt"))
  {
    name.remove(name.length() - 4);
  }

  return name;
}

static void AddRecipeNameToRuntimeList(const char *recipeName)
{
  String name = NormalizeRecipeNameForStorage(recipeName);

  if (name.length() == 0)
  {
    return;
  }

  for (int i = 0; i < recipefiles_count; i++)
  {
    if (name.equalsIgnoreCase(String(recipe_names[i])))
    {
      return;
    }
  }

  if (recipefiles_count >= MAX_RECIPE_FILES)
  {
    return;
  }

  strncpy(recipe_names[recipefiles_count], name.c_str(), MAX_RECIPE_FILENAMELENGTH - 1);
  recipe_names[recipefiles_count][MAX_RECIPE_FILENAMELENGTH - 1] = '\0';

  strncpy(recipefiles_name[recipefiles_count], name.c_str(), MAX_RECIPE_FILENAMELENGTH - 1);
  recipefiles_name[recipefiles_count][MAX_RECIPE_FILENAMELENGTH - 1] = '\0';

  recipefiles_count++;
}

void SPIFFS_AddRecipeToIndex(const char *recipeName)
{
  if (useSDCard)
  {
    return;
  }

  const int MAX_SPIFFS_RECIPES_ALLOWED = 30;

  String name = NormalizeRecipeNameForStorage(recipeName);

  if (name.length() == 0)
  {
    return;
  }

  char recipePath[120] = "";
  snprintf(recipePath, sizeof(recipePath), "/recipe/%s.txt", name.c_str());

  if (!SPIFFS.exists(recipePath))
  {
    Serial.printf("SPIFFS recipe file not found, index not updated: %s\n", recipePath);
    return;
  }

  String recipeList[MAX_SPIFFS_RECIPES_ALLOWED + 1];
  int recipeCount = 0;
  bool alreadyPresent = false;

  File indexFile = SPIFFS.open("/recipe_index.txt", FILE_READ);

  if (indexFile)
  {
    while (indexFile.available() && recipeCount < (MAX_SPIFFS_RECIPES_ALLOWED + 1))
    {
      String line = indexFile.readStringUntil('\n');
      line.trim();

      if (line.length() == 0)
      {
        continue;
      }

      char existingPath[120] = "";
      snprintf(existingPath, sizeof(existingPath), "/recipe/%s.txt", line.c_str());

      // Skip old index entries if their file is already missing.
      if (!SPIFFS.exists(existingPath))
      {
        Serial.printf("Removing stale SPIFFS recipe index entry: %s\n", line.c_str());
        continue;
      }

      if (line.equalsIgnoreCase(name))
      {
        alreadyPresent = true;
      }

      recipeList[recipeCount++] = line;
    }

    indexFile.close();
  }

  if (!alreadyPresent)
  {
    // Round-robin FIFO rule:
    // Keep max 30 SPIFFS recipes. When 31st comes, delete the oldest one.
    while (recipeCount >= MAX_SPIFFS_RECIPES_ALLOWED)
    {
      String oldestName = recipeList[0];

      char oldestPath[120] = "";
      snprintf(oldestPath, sizeof(oldestPath), "/recipe/%s.txt", oldestName.c_str());

      if (SPIFFS.exists(oldestPath))
      {
        SPIFFS.remove(oldestPath);
        Serial.printf("SPIFFS recipe limit reached. Deleted oldest recipe: %s\n", oldestPath);
      }

      for (int i = 1; i < recipeCount; i++)
      {
        recipeList[i - 1] = recipeList[i];
      }

      recipeCount--;
    }

    recipeList[recipeCount++] = name;
    Serial.printf("SPIFFS recipe index added: %s\n", name.c_str());
  }
  else
  {
    Serial.printf("SPIFFS recipe already present in index: %s\n", name.c_str());
  }

  // Rewrite clean index after add/delete/stale cleanup.
  indexFile = SPIFFS.open("/recipe_index.txt", FILE_WRITE);

  if (!indexFile)
  {
    Serial.println("Failed to rewrite SPIFFS recipe index");
    return;
  }

  for (int i = 0; i < recipeCount; i++)
  {
    indexFile.println(recipeList[i]);
  }

  indexFile.close();
}

void Read_RecipesAvailable()
{
  recipefiles_count = 0;
  memset(recipe_names, 0, sizeof(recipe_names));
  memset(recipefiles_name, 0, sizeof(recipefiles_name));

  if (useSDCard)
  {
    File root = SD_MMC.open("/recipe");
    if (!root)
    {
      Serial.println("Failed to open SD /recipe folder");
      return;
    }

    while (true)
    {
      File file = root.openNextFile();
      if (!file) break;

      if (!file.isDirectory())
      {
        String fileName = String(file.name());
        fileName = fileName.substring(fileName.lastIndexOf('/') + 1);

        if (fileName.endsWith(".txt"))
        {
          AddRecipeNameToRuntimeList(fileName.c_str());
        }
      }
      file.close();
    }
    root.close();
  }
  else
  {
    // SPIFFS does not behave like a normal SD folder for /recipe/ listing.
    // So we keep a small recipe_index.txt containing recipe names.
    File indexFile = SPIFFS.open("/recipe_index.txt", FILE_READ);

    if (indexFile)
    {
      while (indexFile.available())
      {
        String recipeName = indexFile.readStringUntil('\n');
        recipeName.trim();

        if (recipeName.length() == 0)
        {
          continue;
        }

        char recipePath[120] = "";
        snprintf(recipePath, sizeof(recipePath), "/recipe/%s.txt", recipeName.c_str());

        if (SPIFFS.exists(recipePath))
        {
          AddRecipeNameToRuntimeList(recipeName.c_str());
        }
        else
        {
          Serial.printf("Recipe index entry missing file: %s\n", recipePath);
        }
      }

      indexFile.close();
    }

    // Immediate fallback: after a BLE upload, on2cook_para.recipename still has
    // the selected/uploaded recipe name. Add it even if index read failed.
    if (on2cook_para.recipename[0] != '\0')
    {
      String lastRecipe = NormalizeRecipeNameForStorage(on2cook_para.recipename);
      char lastRecipePath[120] = "";
      snprintf(lastRecipePath, sizeof(lastRecipePath), "/recipe/%s.txt", lastRecipe.c_str());

      if (SPIFFS.exists(lastRecipePath))
      {
        AddRecipeNameToRuntimeList(lastRecipe.c_str());
      }
    }
  }

  Serial.printf("Recipes available: %d from %s\n", recipefiles_count, useSDCard ? "SD" : "SPIFFS");
}

/*
Read file data and loaded into buffer
*/
void Recipe_ReadFileIntoBuf(uint8_t index)
{
  memset(file_readbuffer, 0, MAX_RECIPE_FILESIZEKB * 1024);
  delay(1);

  if (index >= recipefiles_count)
  {
    Debug::println("Invalid recipe index");
    return;
  }

  if (Spiffs_write_protected_ble == 0)
  {
    Spiffs_write_protected = 1;

    char fname[100] = "";
    sprintf(fname, "/recipe/%s.txt", recipe_names[index]);

    File file;
    if (useSDCard)
      file = SD_MMC.open(fname, FILE_READ);
    else
      file = SPIFFS.open(fname, FILE_READ);

    if (!file)
    {
      Debug::println("Failed to open recipe file for reading");
      Spiffs_write_protected = 0;
      return;
    }

    int i = 0;
    while (file.available() && i < (MAX_RECIPE_FILESIZEKB * 1024 - 1))
    {
      file_readbuffer[i++] = file.read();
    }

    file.close();
    Spiffs_write_protected = 0;
  }
}
bool Recipe_ReadFileIntoBufname(char *name)
{
  memset(file_readbuffer, 0, MAX_RECIPE_FILESIZEKB * 1024);
  delay(1);

  char fname[100] = "";
  if (name[0] == '/')
    strncpy(fname, name, sizeof(fname) - 1);
  else
    snprintf(fname, sizeof(fname), "/recipe/%s.txt", name);

  File file;
  if (useSDCard)
    file = SD_MMC.open(fname, FILE_READ);
  else
    file = SPIFFS.open(fname, FILE_READ);

  if (!file)
  {
    Serial.printf("Failed to open recipe file for reading: %s\n", fname);
    return 1;
  }

  int i = 0;
  while (file.available() && i < (MAX_RECIPE_FILESIZEKB * 1024 - 1))
  {
    file_readbuffer[i++] = file.read();
  }

  file.close();
  return 0;
}

/*
prasing json data  loaded in buffer
*/
void Recipe_ParseJSON()
{
  char command[100] = "";
  // memset(recipe_audioname,0,sizeof(recipe_audioname));
  DynamicJsonDocument doc(20480);

  DeserializationError error = deserializeJson(doc, file_readbuffer, (MAX_RECIPE_FILESIZEKB * 1024));

  if (error)
  {
    // Debug::print("deserializeJson() failed: ");
    Debug::println(error.c_str());
  }
  else
  {
    // const char *rname = doc["name"][0];
    // // recipe_name = doc["name"]
    // strcpy(recipe_name, rname);
    // Debug::printf("recipe_name : %s\r\n", recipe_name);
    // const char *audio1_0 = doc["audio1"][0]; // "1"
    // recipe_audio1 = atoi(audio1_0);
    // const char *audio2_0 = doc["audio2"][0]; // "2"
    // recipe_audio2 = atoi(audio2_0);
    // str_recipeIngredients[cur_recipe_sel_index].
    // Debug::printf("Doc Size %d\r\n", doc.memoryUsage());

    recipeIngredients_counts = 0;
    category = atoi(doc["category"]);
    // Debug::print("category = ");
    // Debug::println(category);
    // Debug::printf("Ingredients\r\n");
    // JsonInteger = doc["category"].as<int>();
    for (JsonObject Ingredient : doc["Ingredients"].as<JsonArray>())
    {
      // Debug::printf("recipeIngredients_counts:%d\r\n", recipeIngredients_counts);
      // Debug::printf("Instructions\r\n");
      const char *PAN_Type = Ingredient["pan_type"] | "<null>";

      const char *Ingredient_id = Ingredient["id"] | "<null>"; // "1", "2", "3", "4", "5", "6", "7", "8", "9"
      // Debug::printf("Line:%d\r\n", __LINE__);
      const char *Ingredient_title = Ingredient["title"] | "<null>"; // "Wash Rice", "Soak Rice", "Spices", "Chilly", ...
      // Debug::printf("Line:%d\r\n", __LINE__);
      const char *Ingredient_text = Ingredient["text"] | "<null>"; // " Take 1 step of Rice in a bowl. Wash & rinse ...
      // Debug::printf("Line:%d\r\n", __LINE__);
      const char *Ingredient_weight = Ingredient["weight"] | "<null>"; // " 1 Cup", "1 Cup", "1 Tbsp.", "1 Tbsp.", "2 ...
      // const char *Ingredient_audio1 = Ingredient["audio1"]; // "3", "4", "5", "6", "7", "8", "9", "10", "11"
      // const char *Ingredient_audio2 = Ingredient["audio2"]; // "27", nullptr, "24", "24", "34", "34", "34", ...
      const char *Ingredient_audioP = Ingredient["audioP"] | "<null>"; // "3", "4", "5", "6", "7", "8", "9", "10", "11"
      // Debug::printf("Line:%d\r\n", __LINE__);
      const char *Ingredient_audioI = Ingredient["audioI"] | "<null>"; // "27", nullptr, "24", "24", "34", "34", "34", ...
      // Debug::printf("Line:%d\r\n", __LINE__);
      const char *Ingredient_audioQ = Ingredient["audioQ"] | "<null>"; // "3", "4", "5", "6", "7", "8", "9", "10", "11"
      // Debug::printf("Line:%d\r\n", __LINE__);
      const char *Ingredient_audioU = Ingredient["audioU"] | "<null>"; // "27", nullptr, "24", "24", "34", "34", "34", ...

      // if(strlen(Ingredient_audioP)>1 && ! (strstr(recipe_audioname, Ingredient_audioP)) )
      // {
      //   sprintf(command,"/audio/%s.mp3",Ingredient_audioP);
      //   if((SPIFFS.exists(command))==0)
      //   {
      //     strcat(recipe_audioname,Ingredient_audioP);
      //     strcat(recipe_audioname,",");
      //   }
      // }
      // if(strlen(Ingredient_audioI)>1 && ! (strstr(recipe_audioname, Ingredient_audioI)))
      // {
      //   sprintf(command,"/audio/%s.mp3",Ingredient_audioI);
      //    if((SPIFFS.exists(command))==0)
      //   {
      //     strcat(recipe_audioname,Ingredient_audioI);
      //     strcat(recipe_audioname,",");
      //   }
      // }
      // if(strlen(Ingredient_audioQ)>1 && ! (strstr(recipe_audioname, Ingredient_audioQ)))
      // {
      //   sprintf(command,"/audio/%s.mp3",Ingredient_audioQ);
      //    if((SPIFFS.exists(command))==0)
      //   {
      //     strcat(recipe_audioname,Ingredient_audioQ);
      //     strcat(recipe_audioname,",");
      //   }
      // }
      // if(strlen(Ingredient_audioU)>1 && ! (strstr(recipe_audioname, Ingredient_audioU)))
      // {
      //   sprintf(command,"/audio/%s.mp3",Ingredient_audioU);
      //    if((SPIFFS.exists(command))==0)
      //   {
      //     strcat(recipe_audioname,Ingredient_audioU);
      //     strcat(recipe_audioname,",");
      //   }
      // }
      // Debug::printf("Line:%d\r\n", __LINE__);
      strcpy(struct_recipeIngredients[recipeIngredients_counts].Type_of_Pan, PAN_Type);
      struct_recipeIngredients[recipeIngredients_counts].id = atoi(Ingredient_id);
      strcpy(struct_recipeIngredients[recipeIngredients_counts].title, Ingredient_title);

      strcpy(struct_recipeIngredients[recipeIngredients_counts].text, Ingredient_text);

      strcpy(struct_recipeIngredients[recipeIngredients_counts].weight, Ingredient_weight);
      // struct_recipeIngredients[recipeIngredients_counts].audio1 = atoi(Ingredient_audio1);
      // struct_recipeIngredients[recipeIngredients_counts].audio2 = atoi(Ingredient_audio2);
      // Debug::printf("Line:%d\r\n", __LINE__);

      strcpy(struct_recipeIngredients[recipeIngredients_counts].audioP, Ingredient_audioP);

      // Debug::printf("Line:%d\r\n", __LINE__);
      strcpy(struct_recipeIngredients[recipeIngredients_counts].audioI, Ingredient_audioI);
      // Debug::printf("Line:%d\r\n", __LINE__);
      strcpy(struct_recipeIngredients[recipeIngredients_counts].audioQ, Ingredient_audioQ);
      // Debug::printf("Line:%d\r\n", __LINE__);
      strcpy(struct_recipeIngredients[recipeIngredients_counts].audioU, Ingredient_audioU);

      // Debug::printf("------- %d -------\r\n", recipeIngredients_counts);
      // Debug::printf("id = %d \r\n", struct_recipeIngredients[recipeIngredients_counts].id);

      if (struct_recipeIngredients[recipeIngredients_counts].title != NULL)
      {
        // Debug::printf("title = %s \r\n", struct_recipeIngredients[recipeIngredients_counts].title);
      }
      if (struct_recipeIngredients[recipeIngredients_counts].text != NULL)
      {
        // Debug::printf("text = %s \r\n", struct_recipeIngredients[recipeIngredients_counts].text);
      }
      if (struct_recipeIngredients[recipeIngredients_counts].weight != NULL)
      {
        // Debug::printf("weight = %s \r\n", struct_recipeIngredients[recipeIngredients_counts].weight);
      }
      // Debug::printf("audio1 = %d \r\n", struct_recipeIngredients[recipeIngredients_counts].audio1);
      // Debug::printf("audio2 = %d \r\n", struct_recipeIngredients[recipeIngredients_counts].audio2);

      if (struct_recipeIngredients[recipeIngredients_counts].audioP != NULL)
      {
        // Debug::printf("audioP = %s \r\n", struct_recipeIngredients[recipeIngredients_counts].audioP);
      }
      if (struct_recipeIngredients[recipeIngredients_counts].audioI != NULL)
      {
        // Debug::printf("audioI = %s \r\n", struct_recipeIngredients[recipeIngredients_counts].audioI);
      }
      if (struct_recipeIngredients[recipeIngredients_counts].audioQ != NULL)
      {
        //  Debug::printf("audioQ = %s \r\n", struct_recipeIngredients[recipeIngredients_counts].audioQ);
      }
      if (struct_recipeIngredients[recipeIngredients_counts].audioU != NULL)
      {
        //   Debug::printf("audioU = %s \r\n", struct_recipeIngredients[recipeIngredients_counts].audioU);
      }
      recipeIngredients_counts++;
      // Debug::printf("recipeIngredients_counts:%d\r\n", recipeIngredients_counts);
      // delay(1);
      //  Serial.flush();
    }

    recipeInstructions_counts = 0;

    Debug::printf("Instructions\r\n");

    for (JsonObject Instruction_item : doc["Instruction"].as<JsonArray>())
    {
      // Debug::printf("recipeInstructions_counts:%d\r\n", recipeInstructions_counts);
      const char *Instruction_item_id = Instruction_item["id"] | "<null>";                               // "1", "2", "3", "4", "5", "6", "7", "8", ...
      const char *Instruction_item_Text = Instruction_item["Text"] | "<null>";                           // "PreHeat", "Oil", "Spices", "Onions", ...
      const char *Instruction_item_Weight = Instruction_item["Weight"] | "<null>";                       // nullptr, "2 Tbsp.", "1 Tbsp.", "2 ...
      const char *Instruction_item_Magnetron_on_time = Instruction_item["Magnetron_on_time"] | "<null>"; // "30", "30", ...
      const char *Instruction_item_Magnetron_power = Instruction_item["Magnetron_power"] | "<null>";     // "100", "100", ...
      const char *Instruction_item_Induction_on_time = Instruction_item["Induction_on_time"] | "<null>"; // "30", "30", ...
      const char *Instruction_item_Induction_power = Instruction_item["Induction_power"] | "<null>";     // "100 ", "100", ...
      // const char *Instruction_item_Audio1 = Instruction_item["Audio1"];                       // "12", "13", "14", "15", "16", "17", ...
      // const char *Instruction_item_Audio2 = Instruction_item["Audio2"];
      const char *Instruction_item_AudioP = Instruction_item["audioP"] | "<null>";
      const char *Instruction_item_AudioI = Instruction_item["audioI"] | "<null>";
      const char *Instruction_item_AudioQ = Instruction_item["audioQ"] | "<null>";
      const char *Instruction_item_AudioU = Instruction_item["audioU"] | "<null>";

      const char *Instruction_item_lid = Instruction_item["lid"] | "<null>";   // "open", "open", "open", "open", "open", ...
      const char *Instruction_item_skip = Instruction_item["skip"] | "<null>"; // "true", "false", "true", "true", ...

      const char *Instruction_item_waittime = Instruction_item["wait_time"] | "<null>"; // "open", "open", "open", "open", "open", ...
      const char *Instruction_item_warmtime = Instruction_item["warm_time"] | "<null>";
      const char *Instruction_item_severity = Instruction_item["mag_severity"] | "<null>";
      const char *Instruction_item_ind_makup = Instruction_item["Indtime_lid_con"] | "<null>";
      const char *Instruction_item_threshold = Instruction_item["threshold"] | "<null>";
      const char *Instruction_item_stirrer = Instruction_item["stirrer_on"] | "<null>";
      const char *Instruction_item_pump = Instruction_item["pump"] | "<null>";
      // Debug::print("Pump: ");
      Debug::println(Instruction_item_pump);
      if (strstr(Instruction_item_pump, "<null>"))
      {
        Instruction_item_pump = Instruction_item["pump_on"] | "<null>";
      }

      /*if(strlen(Instruction_item_AudioP)>1 && ! (strstr(recipe_audioname, Instruction_item_AudioP)) )
      {
        sprintf(command,"/audio/%s.mp3",Instruction_item_AudioP);
        if((SPIFFS.exists(command))==0)
        {
          strcat(recipe_audioname,Instruction_item_AudioP);
          strcat(recipe_audioname,",");
        }
      }
      if(strlen(Instruction_item_AudioI)>1 && ! (strstr(recipe_audioname, Instruction_item_AudioI)))
      {
        sprintf(command,"/audio/%s.mp3",Instruction_item_AudioI);
         if((SPIFFS.exists(command))==0)
        {
          strcat(recipe_audioname,Instruction_item_AudioI);
          strcat(recipe_audioname,",");
        }
      }
      if(strlen(Instruction_item_AudioQ)>1 && ! (strstr(recipe_audioname, Instruction_item_AudioQ)))
      {
        sprintf(command,"/audio/%s.mp3",Instruction_item_AudioQ);
         if((SPIFFS.exists(command))==0)
        {
          strcat(recipe_audioname,Instruction_item_AudioQ);
          strcat(recipe_audioname,",");
        }
      }
      if(strlen(Instruction_item_AudioU)>1 && ! (strstr(recipe_audioname, Instruction_item_AudioU)))
      {
        sprintf(command,"/audio/%s.mp3",Instruction_item_AudioU);
         if((SPIFFS.exists(command))==0)
        {
          strcat(recipe_audioname,Instruction_item_AudioU);
          strcat(recipe_audioname,",");
        }
      }
*/
      struct_recipeInstructions[recipeInstructions_counts].id = atoi(Instruction_item_id);
      strcpy(struct_recipeInstructions[recipeInstructions_counts].text, Instruction_item_Text);
      strcpy(struct_recipeInstructions[recipeInstructions_counts].weight, Instruction_item_Weight);

      struct_recipeInstructions[recipeInstructions_counts].Mag_OnTime = atoi(Instruction_item_Magnetron_on_time);
      struct_recipeInstructions[recipeInstructions_counts].Mag_OnPower = atoi(Instruction_item_Magnetron_power);

      struct_recipeInstructions[recipeInstructions_counts].Ind_OnTime = atoi(Instruction_item_Induction_on_time);
      struct_recipeInstructions[recipeInstructions_counts].Ind_OnPower = atoi(Instruction_item_Induction_power);

      struct_recipeInstructions[recipeInstructions_counts].wait_time = atoi(Instruction_item_waittime);
      struct_recipeInstructions[recipeInstructions_counts].warm_time = atoi(Instruction_item_warmtime);
      struct_recipeInstructions[recipeInstructions_counts].Ind_makeuptime = atoi(Instruction_item_ind_makup);
      struct_recipeInstructions[recipeInstructions_counts].Threshold = atoi(Instruction_item_threshold);
      Debug::printf("threshold: %d\n", struct_recipeInstructions[recipeInstructions_counts].Threshold);
      // struct_recipeInstructions[recipeInstructions_counts].audio1 = atoi(Instruction_item_Audio1);
      // struct_recipeInstructions[recipeInstructions_counts].audio2 = atoi(Instruction_item_Audio2);

      strcpy(struct_recipeInstructions[recipeInstructions_counts].audioP, Instruction_item_AudioP);
      strcpy(struct_recipeInstructions[recipeInstructions_counts].audioI, Instruction_item_AudioI);
      strcpy(struct_recipeInstructions[recipeInstructions_counts].audioQ, Instruction_item_AudioQ);
      strcpy(struct_recipeInstructions[recipeInstructions_counts].audioU, Instruction_item_AudioU);

      if (strstr(Instruction_item_stirrer, "1"))
      {
        struct_recipeInstructions[recipeInstructions_counts].stirrerspeed = Low;
      }
      else if (strstr(Instruction_item_stirrer, "2"))
      {
        struct_recipeInstructions[recipeInstructions_counts].stirrerspeed = Med;
      }
      else if (strstr(Instruction_item_stirrer, "3"))
      {
        struct_recipeInstructions[recipeInstructions_counts].stirrerspeed = High;
      }
      else if (strstr(Instruction_item_stirrer, "4"))
      {
        struct_recipeInstructions[recipeInstructions_counts].stirrerspeed = Vhigh;
      }
      else if (atoi(Instruction_item_stirrer) >= 5)
      {
        struct_recipeInstructions[recipeInstructions_counts].stirrerspeed = High;
      }
      else
      {
        struct_recipeInstructions[recipeInstructions_counts].stirrerspeed = 0;
      }

      // struct_recipeInstructions[recipeInstructions_counts].stirrerspeed=atoi(Instruction_item_stirrer);

      struct_recipeInstructions[recipeInstructions_counts].pumpontime = atoi(Instruction_item_pump);
      Debug::println(struct_recipeInstructions[recipeInstructions_counts].pumpontime);
      if (strstr(Instruction_item_lid, "open"))
      {
        struct_recipeInstructions[recipeInstructions_counts].lid_Open = 1;
      }
      else
      {
        struct_recipeInstructions[recipeInstructions_counts].lid_Open = 0;
      }

      if (strstr(Instruction_item_skip, "true"))
      {
        struct_recipeInstructions[recipeInstructions_counts].skip = 1;
      }
      else
      {
        struct_recipeInstructions[recipeInstructions_counts].skip = 0;
      }
      if (strstr(Instruction_item_severity, "high"))
      {
        struct_recipeInstructions[recipeInstructions_counts].mag_Serevity = 0;
      }
      else
      {
        struct_recipeInstructions[recipeInstructions_counts].mag_Serevity = 1;
      }
      // Debug::printf("------- %d -------\r\n", recipeInstructions_counts);
      // Debug::printf("id = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].id);
      // Debug::printf("text = %s \r\n", struct_recipeInstructions[recipeInstructions_counts].text);
      // Debug::printf("weight = %s \r\n", struct_recipeInstructions[recipeInstructions_counts].weight);
      // Debug::printf("Mag_OnTime = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].Mag_OnTime);
      // Debug::printf("Mag_OnPower = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].Mag_OnPower);
      // Debug::printf("Ind_OnTime = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].Ind_OnTime);
      // Debug::printf("Ind_OnPower = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].Ind_OnPower);
      // // Debug::printf("audio1 = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].audio1);
      // // Debug::printf("audio2 = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].audio2);
      // Debug::printf("lidopen = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].lid_Open);
      // Debug::printf("skip = %d \r\n", struct_recipeInstructions[recipeInstructions_counts].skip);

      recipeInstructions_counts++;
      // Debug::print("recipeInstructions_counts: ");
      // Debug::println(recipeInstructions_counts);
    }
  }
  // doc.~BasicJsonDocument();
}

void Display_ShowMenu()
{
  DispMenu_Ind.menuLocation = 0;
  SimpleMenu *cur = DispMenu_Ind.next(0);
  if (cur != NULL)
  {
    Display_PrintMenu(DISP_IND, cur->name);
  }
  DispMenu_Mag.menuLocation = 0;
  SimpleMenu *cur_mag = DispMenu_Mag.next(0);
  if (cur_mag != NULL)
  {
    Display_PrintMenu(DISP_MAG, cur_mag->name);
  }
}

/*
  return enum MagErrors
  //facing from stand side
  pogo 1 center
        2 right
        3 left

  Connection
  Pogo 1 J5 Left
       2 J7 Right
       3 J11 Center
*/
/*
Checking pogo pin and limitswitch error before microwave on
*/
uint8_t Check_LimitandPogoPins()
{
  bool LimitError = false;
  uint8_t ret = 0;

  // check limits
  if (digitalRead(LIMIT_1) == LOW)
  {
    LimitError = true;
    return MagError_LID_OPEN;
  }

#ifdef POGO_PIN_USED
  // Pogo pins bypassed
  if (digitalRead(47) == LOW)
  {
    return MagError_NOPAN;
  }
#else
  return 0; // No error
#endif
}
/*
check limit switch only once microwave is on
*/
uint8_t Check_Limit()
{
  if (digitalRead(LIMIT_1) == LOW)
  {
    return MagError_LID_OPEN;
  }
  // // pogo pins bypassed
  else
  {
    return 0;
  }
}

bool IsDeviceBusy()
{
  if ((statMachine_Mag.currentState != sm_mag_idle->index) || (statMachine_Ind.currentState != sm_ind_idle->index))
  {
    return true;
  }
  else
  {
    return false;
  }
}

bool IsIndBusy()
{
  if (statMachine_Ind.currentState != sm_ind_idle->index)
  {
    return true;
  }
  else
  {
    return false;
  }
}

bool IsMagBusy()
{
  if (statMachine_Mag.currentState != sm_mag_idle->index)
  {
    return true;
  }
  else
  {
    return false;
  }
}
/*
Send Current status of device to ble application
*/
void FetchCurStatusOfDevice(char *data)
{
  // send device info to app
  if (IsDeviceBusy() == true)
  {
    char temp_buf[255] = "";
    bool flag_IsInIngr = false;
    // check device is in which mode
    // check for recipe mode

    if (flag_RecipeInMode || Log_execution.recipe_mode == 1 || Log_execution.Ingredient_mode == 1 || Log_execution.Cooking_mode == 1)
    {
      // WORKSTATUS=RECIPE,*RECIPENAME*,INGRE/INSTR,*NO*,INSTR_RUN/IDLE,IND_RUN/IND_STOP,*INDPROCESSTIME*,MAG_RUN/MAG_STOP,*MAGPROCESSTIME*
      // sprintf(data, "WORKSTATUS=RECIPE,%s,ingr=%d,inst=%d", recipe_names[cur_recipe_sel_index],Log_execution.Ingredient_mode,Log_execution.Cooking_mode);
      if (Log_execution.recipe_mode == 1)
      {
        sprintf(data, "RECIPE=%s,MODE=Receipe_Sel", recipe_names[cur_recipe_sel_index]);
      }
      else if (Log_execution.Ingredient_mode == 1)
      {
        sprintf(data, "RECIPE=%s,MODE=Ingredient,STEPNO=%d", recipe_names[cur_recipe_sel_index], cur_ingre_sel_index + 1);
      }
      else if (Log_execution.Cooking_mode == 1)
      {
        if (flag_ProcessPauseMag == 1)
        {
          sprintf(data, "RECIPE=%s,MODE=Cooking,STEPNO=%d,IND_RUN=%d,MAG_RUN=%d,STATUS=PAUSE,STIRRER=%d,%d,PUMP=%d,", recipe_names[cur_recipe_sel_index], cur_instruction_sel_index + 1, RecipeInstructionSecs_Ind, RecipeInstructionSecs_Mag, flag_StirrerOn, stir_mode, flag_PumpOn);
        }
        else
        {
          sprintf(data, "RECIPE=%s,MODE=Cooking,STEPNO=%d,IND_RUN=%d,MAG_RUN=%d,STATUS=START,STIRRER=%d,%s,PUMP=%d,", recipe_names[cur_recipe_sel_index], cur_instruction_sel_index + 1, RecipeInstructionSecs_Ind, RecipeInstructionSecs_Mag, flag_StirrerOn, stir_mode, flag_PumpOn);
        }
        // sprintf(data, "RECIPE=%s,MODE=Cooking,STEPNO=%d,IND_RUN=%d,MAG_RUN=%d,", recipe_names[cur_recipe_sel_index],cur_instruction_sel_index+1,RecipeInstructionSecs_Ind,RecipeInstructionSecs_Mag);
      }
    }
    else if (flag_FryInMode)
    {
      if (Log_execution.Fry_mode == 1)
      {

        // if(FryStartSecs_Ind>0 && flag_FryStartRunning_Mag)
        // if(FryStartSecs_Ind>0 && Quickfrymode)
        if (strlen(stir_mode) == 0)
        {
          strcpy(stir_mode, "LOW");
        }
        if (FryStartSecs_Ind > 0 && flag_FryStartRunning_Mag && FryStartSecs_Mag > 0 && flag_FryStartRunning_Ind)
          sprintf(data, "FRYQUICKSTART=RUN,FRYSEC=%d,INDPOWER=%d,THRESHOLD=%d,MICROWAVE=RUN,MAGPOWER=%d,MICROWAVESEC=%d,STIRRER=%d,%s,POWERSAVING=%d", FryStartSecs_Ind, Ind_Power, Threshold_temp_fry, Mag_Power, FryStartSecs_Mag, flag_StirrerOn, stir_mode, (fry_power_saving_time / 60));
        else if (FryStartSecs_Ind > 0 && flag_FryStartRunning_Mag == 0 && FryStartSecs_Mag > 0 && flag_FryStartRunning_Ind)
          sprintf(data, "FRYQUICKSTART=RUN,FRYSEC=%d,INDPOWER=%d,THRESHOLD=%d,MICROWAVE=PAUSE,MAGPOWER=%d,MICROWAVESEC=%d,STIRRER=%d,%s,POWERSAVING=%d", FryStartSecs_Ind, Ind_Power, Threshold_temp_fry, Mag_Power, FryStartSecs_Mag, flag_StirrerOn, stir_mode, (fry_power_saving_time / 60));
        else if (FryStartSecs_Ind > 0 && flag_FryStartRunning_Mag == 0 && flag_FryStartRunning_Ind)
          sprintf(data, "FRYQUICKSTART=RUN,FRYSEC=%d,INDPOWER=%d,THRESHOLD=%d,MICROWAVE=IDLE,MAGPOWER=100,MICROWAVESEC=0,STIRRER=%d,%s,POWERSAVING=%d", FryStartSecs_Ind, Ind_Power, Threshold_temp_fry, flag_StirrerOn, stir_mode, (fry_power_saving_time / 60));
        else if (FryStartSecs_Ind > 0 && flag_FryStartRunning_Mag == 0 && flag_FryStartRunning_Ind == 0)
          sprintf(data, "FRYQUICKSTART=PAUSE,FRYSEC=%d,INDPOWER=%d,THRESHOLD=%d,MICROWAVE=IDLE,MAGPOWER=100,MICROWAVESEC=0,STIRRER=%d,%s,POWERSAVING=%d", FryStartSecs_Ind, Ind_Power, Threshold_temp_fry, flag_StirrerOn, stir_mode, (fry_power_saving_time / 60));
        else if (FryStartSecs_Ind > 0 && flag_FryStartRunning_Mag && flag_FryStartRunning_Ind == 0)
          sprintf(data, "FRYQUICKSTART=PAUSE,FRYSEC=%d,INDPOWER=%d,THRESHOLD=%d,MICROWAVE=RUN,MAGPOWER=100,MICROWAVESEC=%d,STIRRER=%d,%s,POWERSAVING=%ds", FryStartSecs_Ind, Ind_Power, Threshold_temp_fry, FryStartSecs_Mag, flag_StirrerOn, stir_mode, (fry_power_saving_time / 60));
      }
    }
    // check for PreQuickStart
    // check for QuickStartRun
    else if ((statMachine_Ind.currentState != sm_ind_prequickstart->index) || (statMachine_Mag.currentState != sm_mag_prequickstart->index))
    {
      // WORKSTATUS=QUICKSTARTRUN,IND_RUN/IND_STOP/IND_IDLE,"INDPROCESSTIME",MAG_RUN/MAG_STOP/MAG_IDLE,"MAGPROCESSTIME"
      sprintf(data, "INDQUICKSTART=");

      if (statMachine_Ind.currentState != sm_ind_prequickstart->index)
      {
        if (flag_QuickStartRunning_Ind)
        {
          strcat(data, "RUN,");
        }
        else
        {
          strcat(data, "IDLE,");
        }
      }
      else
      {
        strcat(data, "IDLE,");
      }

      sprintf(temp_buf, "IND_RUN=%d,", QuickStartSecs_Ind);
      strcat(data, temp_buf);

      if (statMachine_Mag.currentState != sm_mag_prequickstart->index)
      {
        if (flag_QuickStartRunning_Mag)
        {
          strcat(data, "MAGQUICKSTART=RUN,");
        }
        else
        {
          strcat(data, "MAGQUICKSTART=IDLE,");
        }
      }
      else
      {
        strcat(data, "MAGQUICKSTART=IDLE,");
      }

      sprintf(temp_buf, "MAG_RUN=%d,", QuickStartSecs_Mag);
      strcat(data, temp_buf);
      sprintf(temp_buf, "INDPOWER=%d,", Ind_Power);
      strcat(data, temp_buf);
      sprintf(temp_buf, "STIRRER=%d,%s,PUMP=%d,", flag_StirrerOn, stir_mode, flag_PumpOn);
      strcat(data, temp_buf);
      if (QuickStartSecs_Mag == 0 && QuickStartSecs_Ind == 0)
      {
        sprintf(data, "WORKSTATUS=IDLE");
      }
    }
  }
  else
  {
    sprintf(data, "WORKSTATUS=IDLE");
  }
}
/*
this function fetch recipe from flash given by ble application
and call recipe sel function
*/
void BLE_RecipeSelCallback(char *data)
{
  uint8_t result = 0;
  Debug::printf("BLE Recipe Name : %s\r\n", data);

  // Refresh list before selecting. This is important for SPIFFS fallback mode.
  Read_RecipesAvailable();

  for (int i = 0; i < recipefiles_count; i++)
  {
    if (strstr(data, recipe_names[i]))
    {
      cur_recipe_sel_index = i;
      result = 1;
      break;
    }
  }

  // Direct fallback: if SPIFFS listing/index missed the file but the exact file exists,
  // add it to the runtime list and continue. This prevents "RECIPE=NONE" after upload.
  if (result == 0)
  {
    String recipeName = NormalizeRecipeNameForStorage(data);
    char fname[120] = "";
    snprintf(fname, sizeof(fname), "/recipe/%s.txt", recipeName.c_str());

    bool recipeExists = false;

    if (useSDCard)
    {
      recipeExists = SD_MMC.exists(fname);
    }
    else
    {
      recipeExists = SPIFFS.exists(fname);
    }

    if (recipeExists && recipefiles_count < MAX_RECIPE_FILES)
    {
      AddRecipeNameToRuntimeList(recipeName.c_str());
      cur_recipe_sel_index = recipefiles_count - 1;
      result = 1;
      Serial.printf("Recipe found directly on %s: %s\n", useSDCard ? "SD" : "SPIFFS", fname);
    }
  }

  if (result == 1)
  {
    cur_instruction_sel_index = 0;
    flag_RecipeInstructionCompleted_Mag = 0;
    flag_RecipeInstructionCompleted_Ind = 0;
    cur_ingre_sel_index = 0;

    Debug::printf("Selected Recipe : %s\r\n", recipe_names[cur_recipe_sel_index]);
    Debug::printf("flagind: %d flagmag=%d mode\r\n", flag_RecipeSelfromInd, flag_RecipeSelfromMag, Log_execution.recipe_mode);

    if (flag_RecipeSelfromInd == 1 && Log_execution.recipe_mode == 1)
    {
      flag_ButIndDet = 1;
    }
    else if (flag_RecipeSelfromMag == 1 && Log_execution.recipe_mode == 1)
    {
      flag_ButMagDet = 1;
    }
    else
    {
      flag_DispUpdateDisable_Ind = 1;
      flag_DispUpdateDisable_Mag = 1;
      flag_RecipeSelfromInd = 1;
      flag_ButIndDet = 1;
      statMachine_Ind.transitionTo(sm_ind_recipesel);
    }
  }
  else
  {
    BLE_SendData("RECIPE=NONE");
  }
}


void BLE_MagQuickStartCallback()
{
  // if (statMachine_Mag.currentState != sm_mag_prequickstart->index)
  // {
  //     flag_ButMagDet=1;
  // }
  // else
  if (Log_execution.Cooking_mode == 1 || Log_execution.Ingredient_mode == 1)
  {
  }
  else
  {
    DisplayFunc_QuickStart_Mag();
  }
}

void BLE_IndQuickStartCallback()
{
  // if (statMachine_Ind.currentState != sm_ind_prequickstart->index)
  // {
  //     flag_ButIndDet=1;
  // }
  // else
  {
    if (Log_execution.Cooking_mode == 1 || Log_execution.Ingredient_mode == 1)
    {
    }
    else
    {
      //   flag_FryStartRunning_Ind=1;
      //   Ind_Power=100;
      //   IndController_SetPower(100);
      //   IndController_PowerOn(1);
      //   AudioController_PlayFile_Name("induction_beep");
      //   //AudioController_PlayFile_Name("I Start");
      //   Debug::println("Enter Fry Mode");
      //   fry_lid_close=0;
      //   // Display_PrintMenu(DISP_MAG, "FRY");
      // Display_PrintFry(DISP_MAG,"Set on time","Microwave");
      DisplayFunc_QuickStart_Ind();
    }
  }
}
void BLE_FryQuickStartCallback()
{
  // if (statMachine_Ind.currentState != sm_ind_prequickstart->index)
  // {
  //     flag_ButIndDet=1;
  // }
  // else
  {
    if (Log_execution.Cooking_mode == 1 || Log_execution.Ingredient_mode == 1)
    {
    }
    else
    {
      flag_DispUpdateDisable_Ind = 1;
      flag_DispUpdateDisable_Mag = 1;
      // cur_recipe_sel_index = 0;
      flag_FryselfromInd = 1;
      flag_FryselfromMag = 0;
      recoverythershold = 0;
      flag_FryInMode = 1;
      Log_execution.Fry_mode = 1;
      magon_first = 0;
      // Display_PrintRecipe(DISP_IND, recipe_names[cur_recipe_sel_index]);
      // Quickfrymode=0;
      update_data = 0;
      flag_FryStartRunning_Ind = 1;
      Threshold_temp_fry = 180;
      Ind_Power = 100;
      IndController_SetPower(100);
      IndController_PowerOn(1);
      AudioController_PlayFile_Name("I Start");
      Debug::println("Enter Fry Mode");
      fry_lid_close = 0;
      BLE_SendData("FRYQUICKSTART=START");
      // Display_PrintMenu(DISP_MAG, "FRY");
      Display_PrintFry(DISP_MAG, " Set time", "Microwave");
      statMachine_Ind.transitionTo(sm_ind_fry);
    }
  }
}
/*Microwave ON */
void Mag_On()
{
  // ontime_counter=0;
  // offtime_counter=0;
  digitalWrite(MAG_PIN, HIGH);
  Debug::println("high 3");
  flag_MagOn = 1;
#ifdef DUBAI_DEVICE
  if (INDUCTION_STATE && Ind_Power > 40 /*&& flag_RecipeInstructionRunning_Ind ==0*/)
  {
    Prev_Ind_Power = Ind_Power;
    Ind_Power = 40;
    IndController_SetPower(Ind_Power);
    // Display_PrintPower(DISP_IND, Ind_Power);
    char data[50] = "";
    sprintf(data, "INDPOWER=%d", Ind_Power);
    BLE_SendData(data);
  }
#endif
  // Display_Invert(DISP_MAG, 0);

  // if (Ind_Power > 40)
  // {
  //   Last_Ind_Power = Ind_Power;
  //   Ind_Power = 40;
  //   IndController_SetPower(Ind_Power);
  //   flag_IndPowerChanged = 1;
  // }

  // StirrerOn();
  // MagPower = Power_Perc;
  // MagOnTime = (10000 * Power_Perc);
}
/*M Off */
void Mag_Off()
{
  flag_MagOn = 0;
  digitalWrite(MAG_PIN, LOW);
  // Debug::println("low 3");
#ifdef DUBAI_DEVICE
  if (INDUCTION_STATE)
  {
    Ind_Power = Prev_Ind_Power;
    IndController_SetPower(Ind_Power);
    // Display_PrintPower(DISP_IND, Ind_Power);
    char data[50] = "";
    sprintf(data, "INDPOWER=%d", Ind_Power);
    BLE_SendData(data);
  }
#endif
  // Display_Invert(DISP_MAG, 1);

  // if (flag_IndPowerChanged)
  // {
  //   Ind_Power = Last_Ind_Power;
  //   IndController_SetPower(Ind_Power);
  //   flag_IndPowerChanged = 0;
  // }
}

// void StirrerOn(uint8_t Secs)
// {
//   flag_StirrerOn = 1;
//   digitalWrite(STIRRER_PIN, HIGH);
//   StirrerRunSecs = Secs;
// }
/*Stirrer on flag set */
void StirrerOn()
{
  Display_stirrer(1);
  Display_stirrer_mag(1);
  flag_StirrerOn = 1;
  Debug::println("stirrer on");
  // digitalWrite(STIRRER_PIN, HIGH);
  // StirrerRunSecs = Secs;
}
/*Stirrer on flag reset */
void StirrerOff()
{
  flag_StirrerOn = 0;
  stir_on = 0;
  Display_stirrer(0);
  Display_stirrer_mag(0);
  ledcWrite(Channel, 0);
  ledcWrite(Channel1, 0);
}

void PumpOn(uint8_t Secs)
{
  //   flag_PumpOn = 1;
  //  // digitalWrite(PUMP1_PIN, HIGH);
  //   PumpRunSecs = Secs;
}

void PumpOff()
{
  flag_PumpOn = 0;
  // digitalWrite(6,LOW);
  // delay(10);
  // digitalWrite(6,HIGH);
  ledcWrite(Channel2, 0);
  ledcWrite(Channel3, 0);
}

void ADCRead_Task()
{
  float average = 0;
  // for (int i = 0; i < 5; i++)
  // {
  //   //  select sppropriate function
  //    average += ACS.mA_AC_sampling();
  //   average += ACS.mA_AC();
  // }
  // Mag_cur = average / 10.0;
  if (flag_QuickStartRunning_Mag || flag_RecipeInstructionRunning_Mag)
  {
    Mag_cur = (ACS.mA_AC_sampling() / 1000);
  }
  else
  {
    Mag_cur = 0;
  }
}
int16_t Nvs_VolumeHandler(int16_t newVolume, bool save)
{
  esp_err_t err;
  nvs_handle_t my_handle;
  int16_t volume = 5; // Default value if NVS read fails

  // Open NVS handle
  err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err != ESP_OK)
  {
    Debug::printf("Error (%s) opening NVS!\n", esp_err_to_name(err));
    return volume; // Return default volume
  }

  if (save)
  {
    // Save new volume
    err = nvs_set_i16(my_handle, "volume", newVolume);
    if (err == ESP_OK)
    {
      nvs_commit(my_handle); // Commit changes to NVS
      Debug::printf("Volume %d saved to NVS.\n", newVolume);
    }
    else
    {
      Debug::printf("Failed to save volume to NVS: %s\n", esp_err_to_name(err));
      volume = 5; // Set volume to 5 if save operation fails
    }
  }
  else
  {
    // Read saved volume
    int16_t storedVolume = 0;
    err = nvs_get_i16(my_handle, "volume", &storedVolume);
    if (err == ESP_OK)
    {
      volume = storedVolume;
    }
    else if (err == ESP_ERR_NVS_NOT_FOUND)
    {
      Debug::printf("No stored volume found, using default.\n");
    }
    else
    {
      Debug::printf("Error reading volume from NVS: %s\n", esp_err_to_name(err));
      volume = 5; // Set volume to 5 if read operation fails
    }
  }

  nvs_close(my_handle);

  // Clamp the volume within valid range (0–10)
  if (volume < 0)
    volume = 0;
  if (volume > 10)
    volume = 10;

  return volume;
}

ThermalProtectionState Nvs_ThermalProtectionHandler(ThermalProtectionState newState, bool save)
{
  esp_err_t err;
  nvs_handle_t my_handle;
  ThermalProtectionState state = {false, 0}; // Default state

  // Open NVS handle
  err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err != ESP_OK)
  {
    Debug::printf("Error (%s) opening NVS for thermal protection!\n", esp_err_to_name(err));
    return state;
  }

  if (save)
  {
    // Save thermal protection flag
    err = nvs_set_u8(my_handle, "therm_active", newState.isActive ? 1 : 0);
    if (err != ESP_OK)
    {
      Debug::printf("Failed to save thermal active flag: %s\n", esp_err_to_name(err));
      nvs_close(my_handle);
      return state;
    }

    // Save remaining time
    err = nvs_set_u16(my_handle, "therm_time", newState.remainingTime);
    if (err != ESP_OK)
    {
      Debug::printf("Failed to save thermal time: %s\n", esp_err_to_name(err));
      nvs_close(my_handle);
      return state;
    }

    // Commit changes
    err = nvs_commit(my_handle);
    if (err == ESP_OK)
    {
      Debug::printf("Thermal protection state saved: active=%d, time=%d\n",
                    newState.isActive, newState.remainingTime);
    }
    else
    {
      Debug::printf("Failed to commit thermal protection state: %s\n", esp_err_to_name(err));
    }
  }
  else
  {
    // Read thermal protection flag
    uint8_t isActive = 0;
    err = nvs_get_u8(my_handle, "therm_active", &isActive);
    if (err == ESP_OK)
    {
      state.isActive = (isActive == 1);
    }
    else if (err != ESP_ERR_NVS_NOT_FOUND)
    {
      Debug::printf("Error reading thermal active flag: %s\n", esp_err_to_name(err));
    }

    // Read remaining time
    uint16_t remainingTime = 0;
    err = nvs_get_u16(my_handle, "therm_time", &remainingTime);
    if (err == ESP_OK)
    {
      state.remainingTime = remainingTime;
    }
    else if (err != ESP_ERR_NVS_NOT_FOUND)
    {
      Debug::printf("Error reading thermal time: %s\n", esp_err_to_name(err));
    }
  }

  nvs_close(my_handle);
  return state;
}
/*
update error count in nvs flash
*/
void Nvs_Errcountupdate(uint8_t err_no1, uint8_t errcount1, uint8_t errgen1)
{
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    // NVS partition was truncated and needs to be erased
    // Retry nvs_flash_init
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

  // Open
  Debug::printf("\n");
  Debug::printf("Opening Non-Volatile Storage (NVS) handle...update\n ");
  nvs_handle_t my_handle;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err != ESP_OK)
  {
    Debug::printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
  }
  else
  {
    Debug::printf("Done\n");
  }
  err = nvs_set_u8(my_handle, "errno", err_no1);
  if (err != ESP_OK)
  {
    Debug::println("flash write error..");
  }
  err = nvs_set_u8(my_handle, "errcount", errcount1);
  if (err != ESP_OK)
  {
    Debug::println("flash write error..");
  }
  err = nvs_set_u8(my_handle, "errgen", errgen1);
  if (err != ESP_OK)
  {
    Debug::println("flash write error..");
  }
  struct timeval tv;
  gettimeofday(&tv, NULL);
  err = nvs_set_u64(my_handle, "time", tv.tv_sec);
  if (err != ESP_OK)
  {
    Debug::println("flash write error..");
  }
  nvs_close(my_handle);
}
/*
get errro count from nvs flash
*/
void Nvs_geterrcount()
{
  size_t len = 0;
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    // NVS partition was truncated and needs to be erased
    // Retry nvs_flash_init
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

  // Open
  Debug::printf("\n");
  Debug::printf("Opening Non-Volatile Storage (NVS) handle... ");
  nvs_handle_t my_handle;
  err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err != ESP_OK)
  {
    Debug::printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
  }
  else
  {
    Debug::printf("Done\n");
  }
  err = nvs_get_u8(my_handle, "errno", &err_no);
  switch (err)
  {
  case ESP_OK:
    Debug::printf("Done\n");
    Debug::printf("err_no = %d\n", err_no);
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    printf("The value is not initialized yet!\n");
    err_no = 0;
    err = nvs_set_u8(my_handle, "errno", err_no);
    printf((err != ESP_OK) ? "Failed!\n" : "Done\n");
    break;
  default:
    printf("Error (%s) reading!\n", esp_err_to_name(err));
  }
  err = nvs_get_u8(my_handle, "errcount", &errcount);
  switch (err)
  {
  case ESP_OK:
    Debug::printf("Done\n");
    Debug::printf("errcount = %d\n", errcount);
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    printf("The value is not initialized yet!\n");
    errcount = 1;
    err = nvs_set_u8(my_handle, "errcount", errcount);
    printf((err != ESP_OK) ? "Failed!\n" : "Done\n");
    break;
  default:
    printf("Error (%s) reading!\n", esp_err_to_name(err));
  }
  err = nvs_get_u8(my_handle, "errgen", &errgen);
  switch (err)
  {
  case ESP_OK:
    Debug::printf("Done\n");
    Debug::printf("errgen = %d\n", errgen);
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    printf("The value is not initialized yet!\n");
    errgen = 0;
    err = nvs_set_u8(my_handle, "errgen", errgen);
    printf((err != ESP_OK) ? "Failed!\n" : "Done\n");
    break;
  default:
    printf("Error (%s) reading!\n", esp_err_to_name(err));
  }
  err = nvs_get_u64(my_handle, "time", &time_sec);
  switch (err)
  {
  case ESP_OK:
    Debug::printf("Done\n");
    Debug::printf("time_Sec = %d\n", time_sec);
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    printf("The value is not initialized yet!\n");
    struct timeval tv;
    gettimeofday(&tv, NULL);
    time_sec = tv.tv_sec;
    err = nvs_set_u64(my_handle, "time", time_sec);
    printf((err != ESP_OK) ? "Failed!\n" : "Done\n");
    break;
  default:
    printf("Error (%s) reading!\n", esp_err_to_name(err));
  }
  err = nvs_get_u32(my_handle, "on_count", &dev_oncount);
  switch (err)
  {
  case ESP_OK:
    Debug::printf("Done\n");
    dev_oncount = dev_oncount + 1;
    Debug::printf("on_count = %d\n", dev_oncount);
    err = nvs_set_u32(my_handle, "on_count", dev_oncount);
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    printf("The value is not initialized yet!\n");
    dev_oncount = 1;
    err = nvs_set_u32(my_handle, "on_count", dev_oncount);
    printf((err != ESP_OK) ? "Failed!\n" : "Done\n");
    break;
  default:
    printf("Error (%s) reading!\n", esp_err_to_name(err));
  }

  err = nvs_get_str(my_handle, "ble_name", NULL, &len);
  switch (err)
  {
  case ESP_OK:
    Debug::printf("nvs Done\n");
    break;
  case ESP_ERR_NVS_NOT_FOUND:
    printf("The value is not initialized yet!\n");
    nvs_set_str(my_handle, "ble_name", blename);
    break;
  default:
    printf("Error (%s) reading!\n", esp_err_to_name(err));
  }
  if (len == 0)
  {
    // sprintf(blename,"ON2COOk%s",)
  }
  else
  {
    nvs_get_str(my_handle, "ble_name", blename, &len);
  }
  nvs_close(my_handle);
}
/*
update ble name in nvs flas
*/
void Nvs_updatename(char *name)
{
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    // NVS partition was truncated and needs to be erased
    // Retry nvs_flash_init
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
  // Open
  Debug::printf("\n");
  Debug::printf("Opening Non-Volatile Storage (NVS) handle... ");
  nvs_handle_t my_handle;

  err = nvs_open("storage", NVS_READWRITE, &my_handle);
  if (err != ESP_OK)
  {
    Debug::printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
  }
  else
  {
    Debug::printf("Done\n");
  }
  err = nvs_set_str(my_handle, "ble_name", name);
  if (err != ESP_OK)
  {
    Debug::println("flash write error..");
  }
  nvs_close(my_handle);
}
/*
read serial log data transfer to ble application
*/
void read_file1()
{
  if (useSDCard)
  {
    char fname[100] = "";
    Spiffs_write_protected = 1;
    sprintf(fname, "/log/%s", log_file);
    Serial.println(fname);
    File file = SD_MMC.open(fname);
    if (!file)
    {
      Serial.println("Failed to open file for reading");
    }
    int i = 0;
    while (file.available())
    {
      tempString[i] = file.read();
      i++;
      if (i == 480)
      {
        i = 0;
        BLE_logupadte(tempString);
        memset(tempString, 0, sizeof(tempString));
        delay(5);
      }
    }
    Serial.println("End");
    file.close();
    if (i > 0)
    {
      i = 0;
      BLE_logupadte(tempString);
      memset(tempString, 0, sizeof(tempString));
      delay(5);
    }
    BLE_logupadte(">");
  }
  else
  {
    sprintf(command, "read %s", log_file);
    Debug::println(command);
    Serial1.println(command);
    while (1)
    {
      if (Serial1.available())
      {
        temp[0] = Serial1.read();
        if (temp[0] == 'x')
        {
          temp[0] = Serial1.read();
          temp[0] = Serial1.read();
          temp[0] = Serial1.read();
          temp[0] = Serial1.read();
          break;
        }
      }
    }
    while (1)
    {
      if (Serial1.available())
      {
        static bool data = 0;
        temp[0] = Serial1.read();
        tempString[spot++] = temp[0];
        if (spot == 480)
        {
          spot = 0;
          BLE_logupadte(tempString);
          memset(tempString, 0, sizeof(tempString));
        }
        if (temp[0] == '>')
        {
          BLE_logupadte(tempString);
          spot = 0;
          data = 0;
          break;
        }
      }
      else
      {
        delay(10);
      }
    }
    return;
  }
}

void ListRecipeFiles()
{
  Serial.println("=== LISTING RECIPE FILES ===");

  if (useSDCard)
  {
    // List recipes from SD card
    File recipeDir = SD_MMC.open("/recipe");
    if (!recipeDir)
    {
      Serial.println("Failed to open recipe directory on SD card");
      BLE_SendData("LISTRECIPES=ERROR");
      return;
    }

    if (!recipeDir.isDirectory())
    {
      Serial.println("Recipe path is not a directory on SD card");
      recipeDir.close();
      BLE_SendData("LISTRECIPES=ERROR");
      return;
    }

    int fileCount = 0;
    File file = recipeDir.openNextFile();

    while (file)
    {
      if (!file.isDirectory())
      {
        String fileName = file.name();
        if (fileName.endsWith(".txt"))
        {
          fileCount++;
          Serial.printf("%d. %s (Size: %d bytes)\n",
                        fileCount, fileName.c_str(), file.size());
        }
      }
      file.close();
      file = recipeDir.openNextFile();
    }
    recipeDir.close();

    if (fileCount == 0)
    {
      Serial.println("No recipe files found on SD card");
    }
    else
    {
      Serial.printf("Total recipe files found: %d\n", fileCount);
    }
  }
  else
  {
    // List recipes from SPIFFS
    File recipeDir = SPIFFS.open("/recipe");
    if (!recipeDir)
    {
      Serial.println("Failed to open recipe directory in SPIFFS");
      BLE_SendData("LISTRECIPES=ERROR");
      return;
    }

    if (!recipeDir.isDirectory())
    {
      Serial.println("Recipe path is not a directory in SPIFFS");
      recipeDir.close();
      BLE_SendData("LISTRECIPES=ERROR");
      return;
    }

    int fileCount = 0;
    File file = recipeDir.openNextFile();

    while (file)
    {
      if (!file.isDirectory())
      {
        String fileName = file.name();
        if (fileName.endsWith(".txt"))
        {
          fileCount++;
          // Remove the "/recipe/" prefix from filename for cleaner display
          String displayName = fileName.substring(fileName.lastIndexOf('/') + 1);
          Serial.printf("%d. %s (Size: %d bytes)\n",
                        fileCount, displayName.c_str(), file.size());
        }
      }
      file.close();
      file = recipeDir.openNextFile();
    }
    recipeDir.close();

    if (fileCount == 0)
    {
      Serial.println("No recipe files found in SPIFFS");
    }
    else
    {
      Serial.printf("Total recipe files found: %d\n", fileCount);
    }
  }

  Serial.println("=== END OF RECIPE LIST ===");
  BLE_SendData("LISTRECIPES=COMPLETE");
}
volatile bool readlog_cancel_requested = false;

void ListLogFiles()
{
  Serial.println("=== LISTING LOG FILES ===");

  if (useSDCard)
  {
    File logDir = SD_MMC.open("/log");
    if (!logDir)
    {
      Serial.println("Failed to open log directory on SD card");
      BLE_SendData((char *)"LISTLOGS=ERROR");
      return;
    }

    if (!logDir.isDirectory())
    {
      Serial.println("Log path is not a directory on SD card");
      logDir.close();
      BLE_SendData((char *)"LISTLOGS=ERROR");
      return;
    }

    int fileCount = 0;
    File file = logDir.openNextFile();

    while (file)
    {
      if (!file.isDirectory())
      {
        String fileName = file.name();
        if (fileName.endsWith(".txt"))
        {
          fileCount++;
          String displayName = fileName.substring(fileName.lastIndexOf('/') + 1);
          String message = "LOGFILE=" + displayName;
          BLE_SendData((char *)message.c_str());
          delay(10);
        }
      }

      file.close();
      file = logDir.openNextFile();
    }

    logDir.close();

    if (fileCount == 0)
      Serial.println("No log files found on SD card");
    else
      Serial.printf("Total log files found: %d\n", fileCount);
  }
  else
  {
    File logDir = SPIFFS.open("/log");
    if (!logDir)
    {
      Serial.println("Failed to open log directory in SPIFFS");
      BLE_SendData((char *)"LISTLOGS=ERROR");
      return;
    }

    if (!logDir.isDirectory())
    {
      Serial.println("Log path is not a directory in SPIFFS");
      logDir.close();
      BLE_SendData((char *)"LISTLOGS=ERROR");
      return;
    }

    int fileCount = 0;
    File file = logDir.openNextFile();

    while (file)
    {
      if (!file.isDirectory())
      {
        String fileName = file.name();
        if (fileName.endsWith(".txt"))
        {
          fileCount++;
          String displayName = fileName.substring(fileName.lastIndexOf('/') + 1);

          Serial.printf("%d. %s (Size: %d bytes)\n",
                        fileCount, displayName.c_str(), file.size());

          // Important: SPIFFS branch must also send LOGFILE over BLE.
          String message = "LOGFILE=" + displayName;
          BLE_SendData((char *)message.c_str());
          delay(10);
        }
      }

      file.close();
      file = logDir.openNextFile();
    }

    logDir.close();

    if (fileCount == 0)
      Serial.println("No log files found in SPIFFS");
    else
      Serial.printf("Total log files found: %d\n", fileCount);
  }

  Serial.println("=== END OF LOG LIST ===");
  BLE_SendData((char *)"LISTLOGS=COMPLETE");
}

void HandleReadLog()
{
  Serial.printf("=== READLOG: %s ===\n", readlog_file);

  // ---- ENSURE PATH STARTS WITH /log/ ----
  char fullPath[64] = "/log/";

  if (readlog_file[0] == '/')
  {
    if (strncmp(readlog_file, "/log/", 5) != 0)
    {
      strncpy(fullPath + 5, readlog_file + 1, sizeof(fullPath) - 6);
    }
    else
    {
      strncpy(fullPath, readlog_file, sizeof(fullPath) - 1);
    }
  }
  else
  {
    strncpy(fullPath + 5, readlog_file, sizeof(fullPath) - 6);
  }

  fullPath[sizeof(fullPath) - 1] = '\0';

  Serial.printf("Opening: %s\n", fullPath);

  // ---- OPEN FILE ----
  File file;

  if (useSDCard)
  {
    file = SD_MMC.open(fullPath);
  }
  else
  {
    file = SPIFFS.open(fullPath);
  }

  if (!file || file.isDirectory())
  {
    char err[100];
    snprintf(err, sizeof(err), "READLOG=ERROR:File not found: %s", fullPath);
    BLE_SendData(err);

    if (file)
      file.close();

    return;
  }

  // ---- SEND START ----
  {
    char startMsg[128];
    snprintf(startMsg, sizeof(startMsg), "READLOG=START:%s", fullPath);

    BLE_SendData(startMsg);
    delay(150);
  }

  // ---- SAFER BLE CHUNK SETTINGS ----
  // 180 is safer for most Android BLE connections.
  // Increase only if your Android service properly requests high MTU.
  const size_t MAX_CHUNK = 244;
  const size_t MIN_CHUNK = 128;
  const size_t INITIAL_CHUNK = 180;

  size_t currentChunk = INITIAL_CHUNK;
  uint8_t buf[MAX_CHUNK];

  size_t total = 0;
  int totalChunks = 0;
  int errorCount = 0;
  int chunkSizeChanges = 0;

  int consecutiveErrors = 0;
  int consecutiveSuccess = 0;

  unsigned long transferStartTime = millis();
  unsigned long lastNotifyTime = millis();
  unsigned long lastProgressPrint = millis();

  while (file.available())
  {
    size_t n = file.read(buf, currentChunk);

    if (n > 0)
    {
      characteristic->setValue(buf, n);

      unsigned long notifyStart = millis();
      characteristic->notify();
      unsigned long notifyDuration = millis() - notifyStart;

      totalChunks++;
      total += n;

      // IMPORTANT:
      // Update this every time data is actually sent.
      lastNotifyTime = millis();

      bool likelyError = (notifyDuration > 8);

      if (likelyError)
      {
        consecutiveErrors++;
        consecutiveSuccess = 0;
        errorCount++;

        Serial.printf(
          "[WARN] Slow notify at %u bytes, chunk=%u, took=%lums\n",
          (unsigned)total,
          (unsigned)n,
          notifyDuration
        );

        if (consecutiveErrors >= 3)
        {
          if (currentChunk > MIN_CHUNK)
          {
            currentChunk = max(MIN_CHUNK, currentChunk / 2);
            chunkSizeChanges++;

            Serial.printf(
              "[ADAPT] Reducing chunk to %u bytes due to slow notify\n",
              (unsigned)currentChunk
            );
          }

          delay(60);
          consecutiveErrors = 0;
        }
        else
        {
          delay(35);
        }
      }
      else
      {
        consecutiveSuccess++;
        consecutiveErrors = 0;

        if (consecutiveSuccess >= 15 && currentChunk < MAX_CHUNK)
        {
          currentChunk = min(MAX_CHUNK, currentChunk + 32);
          chunkSizeChanges++;

          Serial.printf(
            "[ADAPT] Increasing chunk to %u bytes\n",
            (unsigned)currentChunk
          );

          consecutiveSuccess = 0;
        }

        if (currentChunk >= 220)
        {
          delay(20);
        }
        else if (currentChunk >= 180)
        {
          delay(16);
        }
        else
        {
          delay(12);
        }
      }

      // Periodic pause to avoid BLE notification queue overflow
      if (total > 0 && total % 2048 == 0)
      {
        delay(80);

        Serial.printf(
          "[PROGRESS] %u bytes sent, chunk=%u, errors=%d\n",
          (unsigned)total,
          (unsigned)currentChunk,
          errorCount
        );
      }

      // Progress print every 3 seconds, not timeout spam
      if (millis() - lastProgressPrint > 3000)
      {
        Serial.printf(
          "[PROGRESS] %u bytes sent so far, chunks=%d\n",
          (unsigned)total,
          totalChunks
        );

        lastProgressPrint = millis();
      }

      // Real stuck check
      if (millis() - lastNotifyTime > 10000)
      {
        Serial.println("[TIMEOUT] No BLE notify progress for 10 seconds");
        break;
      }

      yield();
    }
    else
    {
      Serial.println("[ERROR] File read failed");
      break;
    }
  }

  file.close();

  // ---- SEND END WITH STATISTICS ----
  // Give Android time to process the final data chunk.
  delay(300);

  char endMsg[180];
  snprintf(
    endMsg,
    sizeof(endMsg),
    "READLOG=END:%u bytes|chunks=%d|errors=%d|adaptations=%d",
    (unsigned)total,
    totalChunks,
    errorCount,
    chunkSizeChanges
  );

  // Send END multiple times because this marker is critical.
  // Android will ignore duplicates because transferEnded becomes true.
  BLE_SendData(endMsg);
  delay(150);
  BLE_SendData(endMsg);
  delay(150);
  BLE_SendData(endMsg);

  // ---- PERFORMANCE REPORT ----
  unsigned long durationMs = millis() - transferStartTime;

  Serial.printf("=== READLOG DONE ===\n");
  Serial.printf("File: %s\n", fullPath);
  Serial.printf("Total: %u bytes\n", (unsigned)total);
  Serial.printf("Chunks: %d\n", totalChunks);
  Serial.printf("Errors: %d", errorCount);

  if (totalChunks > 0)
  {
    Serial.printf(" (%.1f%%)\n", errorCount * 100.0 / totalChunks);
  }
  else
  {
    Serial.printf(" (0.0%%)\n");
  }

  Serial.printf("Chunk size changes: %d\n", chunkSizeChanges);
  Serial.printf("Final chunk size: %u bytes\n", (unsigned)currentChunk);
  Serial.printf("Duration: %lu ms\n", durationMs);
  Serial.println("========================\n");
}
void DeleteLogFiles()
{
  Serial.println("=== DELETE ALL LOG FILES ===");

  const char *logDir = "/log";

  if (useSDCard)
  {
    // ── SD_MMC / LittleFS-style ───────────────────────────────────────
    File root = SD_MMC.open(logDir);
    if (!root || !root.isDirectory())
    {
      Serial.printf("Error: Cannot open directory %s\n", logDir);
      if (root)
        root.close();
      BLE_SendData("DELETELOGS=ERROR:Cannot open /log");
      return;
    }

    File file = root.openNextFile();
    while (file)
    {
      if (!file.isDirectory())
      {
        char fullPath[96];
        snprintf(fullPath, sizeof(fullPath), "%s/%s", logDir, file.name());

        Serial.printf("Deleting: %s\n", fullPath);

        if (SD_MMC.remove(fullPath))
        {
          Serial.println("  → OK");
        }
        else
        {
          Serial.println("  → FAILED");
        }
      }
      file.close();
      file = root.openNextFile();
    }
    root.close();
  }
  else
  {
    // ── SPIFFS ─────────────────────────────────────────────────────────
    File root = SPIFFS.open(logDir);
    if (!root || !root.isDirectory())
    {
      Serial.printf("Error: Cannot open directory %s\n", logDir);
      if (root)
        root.close();
      BLE_SendData("DELETELOGS=ERROR:Cannot open /log");
      return;
    }

    File file = root.openNextFile();
    while (file)
    {
      if (!file.isDirectory())
      {
        // SPIFFS already gives us the full path in file.name()
        const char *path = file.name();

        Serial.printf("Deleting: %s\n", path);

        if (SPIFFS.remove(path))
        {
          Serial.println("  → OK");
        }
        else
        {
          Serial.println("  → FAILED");
        }
      }
      file.close();
      file = root.openNextFile();
    }
    root.close();
  }

  // Final feedback
  Serial.println("=== DELETE LOGS FINISHED ===");
  BLE_SendData("DELETELOGS=OK:All log files removed");
}
void ls_file()
{
  if (useSDCard)
  {
    File root = SD_MMC.open("/log");
    File file = root.openNextFile();
    char ls_name[80] = "";
    while (file)
    {
      sprintf(ls_name, "%s\n", file.name());
      BLE_SendData(ls_name);
      file = root.openNextFile();
      memset(ls_name, 0, sizeof(ls_name));
    }
    BLE_SendData("listend");
    file.close();
    root.close();
  }
}
void HandleAutoResume()
{
  if (!should_auto_resume)
  {
    return; // Exit early if no auto-resume is needed
  }

  should_auto_resume = false; // Reset flag to prevent repeated execution
  skip_ingredients = true;
  // Find the index of the last recipe name in recipe_names[]
  int resume_index = -1;
  for (int i = 0; i < recipefiles_count; i++)
  {
    if (strcmp(last_recipe_name, recipe_names[i]) == 0)
    {
      resume_index = i;
      break;
    }
  }

  if (resume_index != -1)
  {
    // Set up for auto-selection (simulate selection from Induction side)
    cur_recipe_sel_index = resume_index;
    flag_RecipeSelfromInd = 1;
    flag_RecipeSelfromMag = 0;
    flag_RecipeInMode = 1;
    Log_execution.recipe_mode = 1;

    // Transition to recipe selection state
    statMachine_Ind.transitionTo(sm_ind_recipesel);
    statMachine_Mag.transitionTo(sm_mag_idle); // Keep Mag in idle or adjust as needed

    // Simulate button press to auto-select and proceed
    flag_ButIndDet = 1; // This will trigger the selection in SM_Func_RecipeSel()

    Serial.printf("Auto-resuming recipe: %s at index %d\n", last_recipe_name, resume_index);
  }
  else
  {
    Serial.printf("Recipe '%s' not found in available recipes - cannot auto-resume\n", last_recipe_name);
  }
}

void ReadLastRecipeLog()
{
  if (!useSDCard)
  {
    Serial.println("SD Card not available for reading log");
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, NULL);

  // ===== FIX: Get current IST time =====
  time_t current_ist_time = tv.tv_sec + (5 * 3600) + (30 * 60); // Current IST time
  struct tm *timeinfo = localtime(&current_ist_time);

  int day = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year = timeinfo->tm_year + 1900;

  char filename[64] = {0};
  int chars_written = snprintf(filename, sizeof(filename), "/log/recipe_log_%d_%d_%d.txt",
                               day, month, (year - 2000));

  if (chars_written < 0 || chars_written >= sizeof(filename))
  {
    Serial.println("Error: Recipe filename buffer overflow");
    return;
  }

  File file = SD_MMC.open(filename, FILE_READ);
  if (!file)
  {
    Serial.printf("Recipe log file does not exist: %s\n", filename);
    return;
  }

  // Get file size
  size_t fileSize = file.size();
  if (fileSize == 0)
  {
    Serial.println("Recipe log file is empty");
    file.close();
    return;
  }

  // Read backwards from end to find last line
  char lastLine[512] = {0};
  int lineIndex = 0;
  bool foundLine = false;

  // Start from end of file and read backwards
  for (int pos = fileSize - 1; pos >= 0 && !foundLine; pos--)
  {
    file.seek(pos);
    char c = file.read();

    // If we find a newline and we have characters, we found the start of last line
    if (c == '\n' && lineIndex > 0)
    {
      foundLine = true;
      break;
    }

    // If it's not a newline or carriage return, add to our line
    if (c != '\n' && c != '\r')
    {
      // Insert at beginning since we're reading backwards
      if (lineIndex < sizeof(lastLine) - 1)
      {
        memmove(lastLine + 1, lastLine, lineIndex);
        lastLine[0] = c;
        lineIndex++;
      }
    }
  }

  // If we didn't find a newline, the file might have only one line
  if (!foundLine && lineIndex == 0)
  {
    file.seek(0);
    lineIndex = 0;
    while (file.available() && lineIndex < sizeof(lastLine) - 1)
    {
      char c = file.read();
      if (c != '\n' && c != '\r')
      {
        lastLine[lineIndex++] = c;
      }
    }
  }

  file.close();

  if (lineIndex > 0)
  {
    lastLine[lineIndex] = '\0';
    Serial.printf("Last recipe log entry: %s\n", lastLine);

    // Extract the 4th field value, IndElapsedtime, and MagElapsedtime
    char tempLine[512];
    strncpy(tempLine, lastLine, sizeof(tempLine) - 1);
    tempLine[sizeof(tempLine) - 1] = '\0';

    // Find commas to isolate fields
    char *firstComma = strchr(tempLine, ',');
    if (firstComma == NULL)
    {
      Serial.println("Invalid log format");
      return;
    }
    *firstComma = '\0'; // Terminate first field

    char *secondComma = strchr(firstComma + 1, ',');
    if (secondComma == NULL)
    {
      Serial.println("Invalid log format");
      return;
    }
    *secondComma = '\0'; // Terminate second field

    char *thirdComma = strchr(secondComma + 1, ',');
    if (thirdComma == NULL)
    {
      Serial.println("Invalid log format");
      return;
    }
    *thirdComma = '\0'; // Terminate third field

    // Extract 4th field
    char *fourthField = thirdComma + 1;
    char *fourthComma = strchr(fourthField, ',');
    if (fourthComma == NULL)
    {
      Serial.println("Invalid log format");
      return;
    }
    *fourthComma = '\0'; // Terminate fourth field
    instructionindex = atoi(fourthField);
    Serial.printf("Value of 4th entry stored: %d\n", instructionindex);

    // Extract IndElapsedtime and MagElapsedtime
    char *indElapsedField = strstr(lastLine, "IndElapsedtime:");
    char *magElapsedField = strstr(lastLine, "MagElapsedtime:");

    if (indElapsedField && magElapsedField)
    {
      indElapsedField += strlen("IndElapsedtime:");
      magElapsedField += strlen("MagElapsedtime:");

      // Extract the numeric values
      indElapsedTime = atoi(indElapsedField);
      magElapsedTime = atoi(magElapsedField);

      Serial.printf("IndElapsedtime stored: %d\n", indElapsedTime);
      Serial.printf("MagElapsedtime stored: %d\n", magElapsedTime);
    }
    else
    {
      Serial.println("Invalid log format - could not extract elapsed times");
    }

    // Extract the last comma-separated value as status
    char *lastComma = strrchr(lastLine, ',');
    if (lastComma == NULL)
    {
      Serial.println("Invalid log format");
      return;
    }
    char *status = lastComma + 1;

    // Extract the first part before first comma to get the IST time
    char tempLine2[512];
    strncpy(tempLine2, lastLine, sizeof(tempLine2) - 1);
    tempLine2[sizeof(tempLine2) - 1] = '\0';

    char *firstComma2 = strchr(tempLine2, ',');
    if (firstComma2 == NULL)
    {
      Serial.println("Invalid log format");
      return;
    }
    *firstComma2 = '\0'; // Terminate to isolate first field

    // ===== FIX: Parse IST time from log (no conversion needed) =====
    time_t log_ist_time = atol(tempLine2); // This is already IST from the log

    // ===== FIX: Calculate time difference using IST times =====
    time_t diff = (current_ist_time > log_ist_time) ? (current_ist_time - log_ist_time) : (log_ist_time - current_ist_time);

    Serial.printf("Current IST time: %lld\n", (long long)current_ist_time);
    Serial.printf("Log IST time: %lld\n", (long long)log_ist_time);
    Serial.printf("Time difference: %lld seconds\n", (long long)diff);

    // THREE CONDITIONS TO TRIGGER AUTO-RESUME:
    // 1. Status is NOT "completed"
    // 2. Status is NOT "aborted"
    // 3. Time difference is <= 90 seconds
    if (strcmp(status, "completed") != 0 && strcmp(status, "aborted") != 0 && diff <= 90)
    {
      // Extract recipe name (second field)
      char *secondComma = strchr(firstComma2 + 1, ',');
      if (secondComma != NULL)
      {
        *secondComma = '\0'; // Terminate to isolate recipe name
        strncpy(last_recipe_name, firstComma2 + 1, sizeof(last_recipe_name) - 1);
        last_recipe_name[sizeof(last_recipe_name) - 1] = '\0';
        should_auto_resume = true; // Set flag for auto-resume
        Serial.printf("Auto-resume triggered for recipe: %s (time diff: %lld sec)\n",
                      last_recipe_name, (long long)diff);
      }
      else
      {
        Serial.println("Invalid log format - could not extract recipe name");
      }
      return;
    }
    else
    {
      Serial.printf("No auto-resume: status=%s, diff=%lld sec\n", status, (long long)diff);
    }
  }
  else
  {
    Serial.println("No valid recipe log entry found");
  }
}
void openfile()
{
  char temp[100] = "";
  sprintf(temp, "/recipe/%s.txt", ble_recipename);

  Check_Directories();

  if (useSDCard)
  {
    recfile = SD_MMC.open(temp, FILE_WRITE);
  }
  else
  {
    recfile = SPIFFS.open(temp, FILE_WRITE);
  }

  if (!recfile)
  {
    Serial.printf("Failed to open recipe file for writing: %s\n", temp);
    Ble_file("ACK_CAN");
  }
  else
  {
    Serial.printf("Recipe file opened on %s: %s\n", useSDCard ? "SD" : "SPIFFS", temp);
    Ble_file("ACK");
  }

  memset(ble_recipename, 0, sizeof(ble_recipename));
}
