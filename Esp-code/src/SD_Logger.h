#ifndef SD_LOGGER_H
#define SD_LOGGER_H

#include <Arduino.h>
#include "SD_MMC.h"
#include <sys/time.h>
#include <Ind_Controller.h>

// ==================== EXTERNAL VARIABLES ====================
// These variables are defined in main code and need to be accessed by logging functions

// Device and system variables
extern uint32_t dev_oncount;
extern char mac_id[30];
extern bool useSDCard;
extern uint32_t snapshot_ind_secs;
extern uint32_t snapshot_mag_secs;
// Temperature and sensor variables
extern float Mag_cur;
extern float coil_temp;
extern float pcb_temp;
extern float oil_temp;

// Power and control variables
extern uint8_t Ind_Power;
extern uint8_t Mag_Power;

// Recipe timing variables
extern volatile uint16_t RecipeInstructionSecs_Ind;
extern volatile uint16_t RecipeInstructionSecs_Mag;

// Recipe navigation variables
extern uint8_t cur_recipe_sel_index;
extern uint8_t cur_instruction_sel_index;
extern uint8_t recipeIngredients_counts;
extern uint8_t recipeInstructions_counts;
extern uint8_t category;

// ==================== EXTERNAL STRUCTURES ====================

// Recipe ingredients structure
typedef struct
{
  char Type_of_Pan[5];
  uint8_t id;
  char title[20];
  char text[200];
  char weight[20];
  char audioP[20];
  char audioI[20];
  char audioQ[20];
  char audioU[20];
} recipe_Ingredients_;

// Recipe instructions structure
typedef struct
{
  uint8_t id;
  char text[20];
  char weight[20];
  uint16_t Mag_OnTime;
  uint8_t Mag_OnPower;
  uint16_t Ind_OnTime;
  uint8_t Ind_OnPower;
  uint16_t wait_time;
  uint16_t warm_time;
  uint16_t elapsed_time;
  uint16_t adjusted_wait_time;
  bool mag_Serevity;
  uint16_t Ind_makeuptime;
  uint16_t Threshold;
  char audioP[20];
  char audioI[20];
  char audioQ[20];
  char audioU[20];
  uint8_t stirrerspeed;
  uint16_t pumpontime;
  bool lid_Open;
  bool skip;
} recipe_Instructions_;


// External structure instances
#define MAX_RECIPE_INGREDIENTS 100
#define MAX_RECIPE_INSTRUCTIONS 100
#define MAX_RECIPE_FILES 200
#define MAX_RECIPE_FILENAMELENGTH 40

extern recipe_Ingredients_ struct_recipeIngredients[MAX_RECIPE_INGREDIENTS];
extern recipe_Instructions_ struct_recipeInstructions[MAX_RECIPE_INSTRUCTIONS];
extern char recipe_names[MAX_RECIPE_FILES][MAX_RECIPE_FILENAMELENGTH];
extern bool useSDCard; 
// ==================== EXTERNAL HELPER FUNCTIONS ====================
// These functions are defined in other files and used by logging

// Induction controller functions
extern uint8_t Indcontroller_IGBTTemp();
extern uint8_t Indcontroller_GlassTemp();
extern uint8_t Indcontroller_IndCurr();
extern uint8_t Indcontroller_IndVolt();

// Check functions
extern uint8_t Check_LimitandPogoPins();

// Temperature reading function
extern float readNTC_Pulldown(int pin);

// ADC reading task
extern void ADCRead_Task();

// ==================== LOGGING FUNCTIONS ====================

/**
 * @brief Log the complete recipe configuration at the start of execution
 * Dumps all ingredients and instructions to the recipe log file
 */
void LogCompleteRecipe();

/**
 * @brief Update device and recipe logs with current operational data
 * 
 * @param run_mode 0=Quick start mode, 1=Recipe mode, 2=Fry mode
 * @param ind true if induction is running
 * @param mag true if magnetron is running
 * @param recipe_status Optional status string (e.g., "completed", "aborted", "voltage error")
 *                      If provided, logs to device log with status. If nullptr, logs normal data.
 */
void UpdateLog(bool run_mode, bool ind, bool mag, const char *recipe_status = nullptr);

/**
 * @brief Update test log during device testing phases
 * 
 * @param test_phase Current test phase (0=Lid test, 1=Full power, 2=Power sweep, 3=Extended)
 * @param test_substep Sub-step within phase (for phase 2 power levels)
 * @param ind_running true if induction is currently running
 * @param mag_running true if magnetron is currently running
 * @param pump_running true if pump is currently running
 * @param phase_name Name/description of current phase
 * @param error_msg Optional error message to log
 */
void UpdateTestLog(uint8_t test_phase, uint8_t test_substep, bool ind_running, bool mag_running,
                   bool pump_running, const char *phase_name, const char *error_msg);

/**
 * @brief Log summary statistics at the end of a test phase
 * 
 * @param test_phase Phase number (1, 2, or 3)
 * @param phase_name Name of the phase
 * @param mean_ind_current Average induction current during phase
 * @param mean_mag_current Average magnetron current during phase
 * @param mean_ind_voltage Average induction voltage during phase
 * @param duration_sec Total duration of phase in seconds
 * @param power_level Power level (for phase 2 power sweep, 0 otherwise)
 * @param error_count Total errors that occurred in phase
 * @param last_error Last error message (or nullptr if no errors)
 */
void LogPhaseSummary(uint8_t test_phase, const char *phase_name,
                     float mean_ind_current, float mean_mag_current,
                     float mean_ind_voltage, uint16_t duration_sec,
                     uint8_t power_level, uint16_t error_count,
                     const char *last_error);

/**
 * @brief Log individual lid test open/close events
 * 
 * @param cycle_number Current cycle number (1-5)
 * @param is_opening true if lid is opening, false if closing
 * @param limit_switch_triggered true if limit switch was triggered correctly
 */
void LogLidTestEvent(uint8_t cycle_number, bool is_opening, bool limit_switch_triggered);

/**
 * @brief Log phase header when starting a new test phase
 * 
 * @param test_phase Phase number
 * @param phase_name Name of the phase
 * @param ind_power Induction power percentage
 * @param mag_power Magnetron power percentage
 */
void LogPhaseHeader(uint8_t test_phase, const char *phase_name, uint8_t ind_power, uint8_t mag_power);

/**
 * @brief Log summary of lid test results after all cycles complete
 * 
 * @param close_triggered Number of close events that triggered the switch
 * @param close_not_triggered Number of close events that didn't trigger the switch
 * @param open_triggered Number of open events that released the switch
 * @param open_not_triggered Number of open events that didn't release the switch
 */
void LogLidTestSummary(uint8_t close_triggered, uint8_t close_not_triggered,
                       uint8_t open_triggered, uint8_t open_not_triggered);

void Ble_livelog();

// ==================== RUNTIME SUMMARY ====================
// Increment these every second in SM_Func_RecipeCooking() per-second tick:
//   if (flag_RecipeInstructionRunning_Ind) snapshot_ind_secs++;
//   if (flag_RecipeInstructionRunning_Mag) snapshot_mag_secs++;
// Then call UpdateRuntimeSummary(snapshot_ind_secs, snapshot_mag_secs)
// on both "completed" and "aborted", then reset both to 0.

void UpdateRuntimeSummary(uint32_t ind_run_seconds, uint32_t mag_run_seconds);

#endif // SD_LOGGER_H