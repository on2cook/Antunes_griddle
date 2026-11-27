#include "SD_Logger.h"
#include "BLE_Controller.h"
#include "pins.h"

// ==================== STATIC VARIABLES FOR ERROR TRACKING ====================
// These track errors within test phases
static uint16_t error_count_phase1 = 0;
static uint16_t error_count_phase2 = 0;
static uint16_t error_count_phase3 = 0;
static char last_error_msg[128] = {0};
static uint16_t phase_error_count = 0;

extern on2cook_parameters on2cook_para;
extern bool live_log ;

// ==================== LOGGING FUNCTION IMPLEMENTATIONS ====================

void LogCompleteRecipe()
{
  if (!useSDCard)
  {
    Serial.println("SD Card not available - skipping recipe dump");
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, NULL);
  time_t ist_time = tv.tv_sec + (5 * 3600) + (30 * 60);
  struct tm *timeinfo = localtime(&ist_time);
  int day = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year = timeinfo->tm_year + 1900;

  char recipe_dump_filename[80] = {0};
  snprintf(recipe_dump_filename, sizeof(recipe_dump_filename),
           "/log/recipe_log_%d_%d_%d.txt",
           day, month, (year - 2000));

  File dump_file = SD_MMC.open(recipe_dump_filename, FILE_APPEND);
  if (!dump_file)
  {
    Serial.print("Failed to open recipe dump file: ");
    Serial.println(recipe_dump_filename);
    return;
  }

  // Write header with timestamp and recipe name
  dump_file.println("=================================================");
  dump_file.printf("RECIPE START LOG - %llu\n", on2cook_para.UTC_Time);
  dump_file.printf("Recipe: %s\n", recipe_names[cur_recipe_sel_index]);
  dump_file.printf("MAC ID: %s\n", mac_id);
  dump_file.printf("Category: %d\n", category);
  dump_file.println("=================================================");

  // Log all ingredients
  dump_file.printf("\n--- INGREDIENTS (Total: %d) ---\n", recipeIngredients_counts);
  for (int i = 0; i < recipeIngredients_counts; i++)
  {
    dump_file.printf("\nIngredient %d:\n", i + 1);
    dump_file.printf("  ID: %d\n", struct_recipeIngredients[i].id);
    dump_file.printf("  Pan Type: %s\n", struct_recipeIngredients[i].Type_of_Pan);
    dump_file.printf("  Title: %s\n", struct_recipeIngredients[i].title);
    dump_file.printf("  Text: %s\n", struct_recipeIngredients[i].text);
    dump_file.printf("  Weight: %s\n", struct_recipeIngredients[i].weight);
  }

  // Log all instructions
  dump_file.printf("\n--- INSTRUCTIONS (Total: %d) ---\n", recipeInstructions_counts);
  for (int i = 0; i < recipeInstructions_counts; i++)
  {
    dump_file.printf("\nStep %d:\n", i + 1);
    dump_file.printf("  ID: %d\n", i + 1);
    dump_file.printf("  Text: %s\n", struct_recipeInstructions[i].text);
    dump_file.printf("  Weight: %s\n", struct_recipeInstructions[i].weight);
    dump_file.printf("  Mag OnTime: %u sec\n", struct_recipeInstructions[i].Mag_OnTime);
    dump_file.printf("  Mag Power: %u%%\n", struct_recipeInstructions[i].Mag_OnPower);
    dump_file.printf("  Ind OnTime: %u sec\n", struct_recipeInstructions[i].Ind_OnTime);
    dump_file.printf("  Ind Power: %u%%\n", struct_recipeInstructions[i].Ind_OnPower);
    dump_file.printf("  Lid Open: %d\n", struct_recipeInstructions[i].lid_Open);
    dump_file.printf("  Skip: %d\n", struct_recipeInstructions[i].skip);
    dump_file.printf("  Stirrer Speed: %d\n", struct_recipeInstructions[i].stirrerspeed);
    dump_file.printf("  Pump On Time: %d sec\n", struct_recipeInstructions[i].pumpontime);
  }

  dump_file.println("\n=================================================");
  dump_file.println("END OF RECIPE CONFIGURATION");
  dump_file.println("=================================================\n");

  dump_file.close();
  Serial.println("Complete recipe logged successfully");
}

void UpdateLog(bool run_mode, bool ind, bool mag, const char *recipe_status)
{
  if (!useSDCard)
  {
    return;
  }
  ADCRead_Task();
  int chars_written;
  char dev_log_buf[2056] = {0};
  char rec_log_buf[2056] = {0};
  char dev_filename[64] = {0};
  char rec_filename[64] = {0};
  struct timeval tv;

  gettimeofday(&tv, NULL);
  
  // Convert UTC to IST for ALL operations
  time_t ist_time = tv.tv_sec + (5 * 3600) + (30 * 60); // Add 5:30 for IST
  struct tm *timeinfo = localtime(&ist_time);
  
  int day   = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year  = timeinfo->tm_year + 1900;
  int hour  = timeinfo->tm_hour;

  // Populate on2cook_para structure
  // Store IST time instead of UTC
  on2cook_para.UTC_Time = ist_time;  // Actually storing IST now
  strcpy(on2cook_para.MAC_id, mac_id);
  on2cook_para.ON_count = dev_oncount;
  on2cook_para.IGBT_Temp = Indcontroller_IGBTTemp();
  on2cook_para.Glass_Temp = Indcontroller_GlassTemp();
  on2cook_para.Ambient_temp = readNTC_Pulldown(MAG_ADC_TEMP);
  on2cook_para.Magnetron_Curernt = Mag_cur;

  // Get raw values first for debugging
  float raw_ind_curr = Indcontroller_IndCurr();
  float raw_ind_volt = Indcontroller_IndVolt();

  // Apply scaling
  on2cook_para.Induction_current = raw_ind_curr * 0.055;
  on2cook_para.Induction_voltage = raw_ind_volt / 0.526;

  on2cook_para.Coil_Temp = coil_temp;
  on2cook_para.Pan_Temp = oil_temp;
  on2cook_para.Pcb_Temp = pcb_temp;
  on2cook_para.mode = run_mode;
  on2cook_para.mag_on = mag;
  on2cook_para.ind_on = ind;
  on2cook_para.IndPower = Ind_Power;
  on2cook_para.total_step = recipeInstructions_counts;
  on2cook_para.step_no = cur_instruction_sel_index;
  on2cook_para.Ind_recipe_time = RecipeInstructionSecs_Ind;
  on2cook_para.Mag_recipe_time = RecipeInstructionSecs_Mag;
  on2cook_para.Xmer_ntc = readNTC_Pulldown(ntc_transformer);
  on2cook_para.Mag_ntc = readNTC_Pulldown(ntc_magnetron);

  // Safer recipename handling
  if (cur_recipe_sel_index >= 0 && cur_recipe_sel_index < 100)
  {
    strncpy(on2cook_para.recipename, recipe_names[cur_recipe_sel_index], sizeof(on2cook_para.recipename) - 1);
    on2cook_para.recipename[sizeof(on2cook_para.recipename) - 1] = '\0';
  }
  else
  {
    on2cook_para.recipename[0] = '\0';
  }

  // Early return if SD card not available
  if (!useSDCard)
  {
    Serial.println("SD Card not available - skipping log");
    return;
  }

  // ========== DEVICE LOG ==========
  if (recipe_status != nullptr)
  {
    chars_written = snprintf(dev_log_buf, sizeof(dev_log_buf),
                             "%llu,%s,CookMode:%s,IndPower:%d,Voltage:%.2f,IndCurr:%.2f,MagCurr:%.2f,%s\n",
                             on2cook_para.UTC_Time,  // Now contains IST
                             on2cook_para.MAC_id,
                             GetCookingModeName(on2cook_para.cooking_mode),
                             on2cook_para.IndPower,
                             on2cook_para.Induction_voltage,
                             on2cook_para.Induction_current,
                             on2cook_para.Magnetron_Curernt,
                             recipe_status);
  }
  else
  {
    chars_written = snprintf(dev_log_buf, sizeof(dev_log_buf),
                             "%llu,%s,CookMode:%s,IndPower:%d,Voltage:%.2f,IndCurr:%.2f,MagCurr:%.2f,ONcount:%d,IGBTtemp:%d,GlassTemp:%d,Ambient:%.2f,Xmer_temp:%.2f,Mag_temp:%.2f\n",
                             on2cook_para.UTC_Time,  // Now contains IST
                             on2cook_para.MAC_id,
                             GetCookingModeName(on2cook_para.cooking_mode),
                             on2cook_para.IndPower,
                             on2cook_para.Induction_voltage,
                             on2cook_para.Induction_current,
                             on2cook_para.Magnetron_Curernt,
                             on2cook_para.ON_count,
                             on2cook_para.IGBT_Temp,
                             on2cook_para.Glass_Temp,
                             on2cook_para.Ambient_temp,
                             on2cook_para.Xmer_ntc,
                             on2cook_para.Mag_ntc);
  }
  
  if (chars_written < 0 || chars_written >= sizeof(dev_log_buf))
  {
    Serial.println("Error: Device log buffer overflow - skipping");
    return;
  }

  chars_written = snprintf(dev_filename, sizeof(dev_filename),
                           "/log/device_log_%d_%d_%d_%02d.txt",
                           day, month, (year - 2000), hour);

  if (chars_written < 0 || chars_written >= sizeof(dev_filename))
  {
    Serial.println("Error: Device filename buffer overflow - skipping");
    return;
  }

  File dev_file = SD_MMC.open(dev_filename, FILE_APPEND);
  if (!dev_file)
  {
    Serial.print("Failed to open device file: ");
    Serial.println(dev_filename);
  }
  else
  {
    if (!dev_file.print(dev_log_buf))
    {
      Serial.println("Failed to write device log");
    }
    dev_file.close();
  }

  // ========== RECIPE LOG ==========
  if (run_mode == 1)
  {
    if (recipe_status != nullptr)
    {
      // Recipe status mode
      char safe_recipename[101] = {0};
      if (cur_recipe_sel_index >= 0 && cur_recipe_sel_index < 100)
      {
        strncpy(safe_recipename, recipe_names[cur_recipe_sel_index], sizeof(safe_recipename) - 1);
      }
      else
      {
        strcpy(safe_recipename, "Unknown");
      }

      chars_written = snprintf(rec_log_buf, sizeof(rec_log_buf),
                               "%llu,%s,%d,%d,%s\n",
                               on2cook_para.UTC_Time,
                               safe_recipename,
                               on2cook_para.total_step,
                               on2cook_para.step_no,
                               recipe_status);
    }
    else
    {
      // Normal recipe logging
      char safe_recipename[101] = {0};
      char safe_steptext[101] = {0};

      if (cur_recipe_sel_index >= 0 && cur_recipe_sel_index < 100)
      {
        strncpy(safe_recipename, recipe_names[cur_recipe_sel_index], sizeof(safe_recipename) - 1);
      }
      else
      {
        strcpy(safe_recipename, "Unknown");
      }

      if (cur_instruction_sel_index < recipeInstructions_counts)
      {
        strncpy(safe_steptext, struct_recipeInstructions[cur_instruction_sel_index].text,
                sizeof(safe_steptext) - 1);
      }
      else
      {
        strcpy(safe_steptext, "N/A");
      }

       chars_written = snprintf(rec_log_buf, sizeof(rec_log_buf),
                               "%llu,%s,%d,%d,Voltage:%.2f,Ind_current:%.2f,Mag_current:%.2f,IGBT_temp:%d,Glass_temp:%d,Xmer_temp:%.2f,Mag_temp:%.2f,MagOnTime:%u,MagOnPower:%u,IndOnTime:%u,IndOnPower:%u,IndElapsedtime:%d,MagElapsedtime:%d,Pumpontime:%d\n",
                               on2cook_para.UTC_Time,
                               on2cook_para.recipename,
                               on2cook_para.total_step,
                               on2cook_para.step_no,
                               on2cook_para.Induction_voltage,
                               on2cook_para.Induction_current,
                               on2cook_para.Magnetron_Curernt,
                               on2cook_para.IGBT_Temp,
                               on2cook_para.Glass_Temp,
                               on2cook_para.Xmer_ntc,
                               on2cook_para.Mag_ntc,
                               struct_recipeInstructions[cur_instruction_sel_index].Mag_OnTime,
                               struct_recipeInstructions[cur_instruction_sel_index].Mag_OnPower,
                               struct_recipeInstructions[cur_instruction_sel_index].Ind_OnTime,
                               struct_recipeInstructions[cur_instruction_sel_index].Ind_OnPower,
                               on2cook_para.Ind_recipe_time,
                              on2cook_para.Mag_recipe_time,
                              struct_recipeInstructions[cur_instruction_sel_index].pumpontime);
    }

    if (chars_written < 0 || chars_written >= sizeof(rec_log_buf))
    {
      Serial.println("Error: Recipe log buffer overflow - skipping");
      return;
    }

    chars_written = snprintf(rec_filename, sizeof(rec_filename),
                             "/log/recipe_log_%d_%d_%d.txt",
                             day, month, (year - 2000));

    if (chars_written < 0 || chars_written >= sizeof(rec_filename))
    {
      Serial.println("Error: Recipe filename buffer overflow - skipping");
      return;
    }

    File rec_file = SD_MMC.open(rec_filename, FILE_APPEND);
    if (!rec_file)
    {
      Serial.print("Failed to open recipe file: ");
      Serial.println(rec_filename);
    }
    else
    {
      if (!rec_file.print(rec_log_buf))
      {
        Serial.println("Failed to write recipe log");
      }
      rec_file.close();
    }
  }
}

void Ble_livelog() {
    char send_buf[150] = "", temp1[100] = "";
    
    if (live_log == 1) {
        ADCRead_Task();
        int raw_ind_curr = Indcontroller_IndCurr();
        float raw_ind_volt = Indcontroller_IndVolt();
        // Apply scaling
        on2cook_para.Induction_current = raw_ind_curr ;
        on2cook_para.Induction_voltage = raw_ind_volt / 0.526;
      

        snprintf(send_buf, sizeof(send_buf), "log=%ld,", (long)on2cook_para.UTC_Time);
        strcat(send_buf, mac_id);
        
        // FIX: Use snprintf with proper format and size checking
        snprintf(temp1, sizeof(temp1), ",%d,%d,%d,%.2f,%.2f,%d,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,",
        on2cook_para.ON_count,
        on2cook_para.IGBT_Temp,
        on2cook_para.Glass_Temp,
        (double)on2cook_para.Ambient_temp,
        (double)on2cook_para.Magnetron_Curernt,
        raw_ind_curr,   // NOW %.2f format!
        (double)on2cook_para.Induction_voltage,   // NOW %.2f format!
        (double)on2cook_para.Coil_Temp,
        (double)on2cook_para.Pan_Temp,
        (double)on2cook_para.Pcb_Temp,
        on2cook_para.mode,
        on2cook_para.mag_on,
        on2cook_para.ind_on);
        
        strcat(send_buf, temp1);
        strcat(send_buf, on2cook_para.recipename);
        
        memset(temp1, 0, sizeof(temp1));
        snprintf(temp1, sizeof(temp1), ",%d,%d,%d", 
                on2cook_para.step_no, 
                on2cook_para.total_step, 
                on2cook_para.time_left);
        strcat(send_buf, temp1);
        
        Serial.println(send_buf);
        characteristic->setValue(send_buf);
        characteristic->notify();
    }
}

void UpdateTestLog(uint8_t test_phase, uint8_t test_substep, bool ind_running, bool mag_running,
                   bool pump_running, const char *phase_name, const char *error_msg)
{
  if (!useSDCard)
  {
    return;
  }

  // Track errors when they occur
  if (error_msg != nullptr && strlen(error_msg) > 0)
  {
    phase_error_count++;
    strncpy(last_error_msg, error_msg, sizeof(last_error_msg) - 1);
    last_error_msg[sizeof(last_error_msg) - 1] = '\0';
  }

  ADCRead_Task();

  // Get current time
  struct timeval tv;
  gettimeofday(&tv, NULL);
  time_t ist_time = tv.tv_sec + (5 * 3600) + (30 * 60); // IST timezone
  struct tm *timeinfo = localtime(&ist_time);

  int day = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year = timeinfo->tm_year + 1900;
  int hour = timeinfo->tm_hour;
  int minute = timeinfo->tm_min;
  int second = timeinfo->tm_sec;

  // Read current system parameters
  int igbt_temp = Indcontroller_IGBTTemp();
  int glass_temp = Indcontroller_GlassTemp();
  float temp_magnetron = readNTC_Pulldown(ntc_magnetron);
  float temp_transformer = readNTC_Pulldown(ntc_transformer);
  float temp_ambient = readNTC_Pulldown(MAG_ADC_TEMP);
  float mag_current = Mag_cur;
  float ind_current = Indcontroller_IndCurr() * 0.055;
  float ind_voltage = Indcontroller_IndVolt() / 0.526;

  // Get current power levels
  uint8_t current_ind_power = Ind_Power;
  uint8_t current_mag_power = Mag_Power;

  // Check for errors
  bool lid_is_closed = (Check_LimitandPogoPins() == 0);  // Assuming 0 means OK

  // Create filename
  char filename[64] = {0};
  snprintf(filename, sizeof(filename),
           "/log/test_log_%d_%d_%d.txt",
           day, month, (year - 2000));

  // Open file and append log entry
  File test_file = SD_MMC.open(filename, FILE_APPEND);
  if (!test_file)
  {
    return;
  }

  // For Phase 0 (Lid Test), use compact format - logged by LogLidTestEvent
  if (test_phase == 0)
  {
    // Don't log here - let LogLidTestEvent handle Phase 0
    test_file.close();
    return;
  }
  else
  {
    // For Phases 1, 2, 3: Compact single-line format - ALWAYS LOG
    test_file.printf("[%02d:%02d:%02d] P%d IGBT:%d Glass:%d Amb:%.1f Trans:%.1f Mag:%.1f | IndV:%.2f IndI:%.3f MagI:%.3f",
                     hour, minute, second, test_phase,
                     igbt_temp, glass_temp, temp_ambient,
                     temp_transformer, temp_magnetron,
                     ind_voltage, ind_current, mag_current);

    // Add power level for phase 2
    if (test_phase == 2)
    {
      test_file.printf(" | Power:%d%%", current_ind_power);
    }

    // Add error if present
    if (error_msg != nullptr && strlen(error_msg) > 0)
    {
      test_file.printf(" | ERROR: %s", error_msg);
    }

    test_file.println();
  }

  test_file.close();
}

void LogPhaseSummary(uint8_t test_phase, const char *phase_name,
                     float mean_ind_current, float mean_mag_current,
                     float mean_ind_voltage, uint16_t duration_sec,
                     uint8_t power_level, uint16_t error_count,
                     const char *last_error)
{
  if (!useSDCard)
  {
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, NULL);
  time_t ist_time = tv.tv_sec + (5 * 3600) + (30 * 60);
  struct tm *timeinfo = localtime(&ist_time);

  int day = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year = timeinfo->tm_year + 1900;
  int hour = timeinfo->tm_hour;
  int minute = timeinfo->tm_min;
  int second = timeinfo->tm_sec;

  char filename[64] = {0};
  snprintf(filename, sizeof(filename),
           "/log/test_log_%d_%d_%d.txt",
           day, month, (year - 2000));

  File test_file = SD_MMC.open(filename, FILE_APPEND);
  if (!test_file)
  {
    return;
  }

  // Write phase/sub-phase summary header
  test_file.println("\n#################################################");
  if (test_phase == 2)
  {
    test_file.printf("#   POWER LEVEL %d%% SUMMARY - STATISTICAL DATA  #\n", power_level);
  }
  else
  {
    test_file.println("#          PHASE SUMMARY - STATISTICAL DATA     #");
  }
  test_file.println("#################################################");
  test_file.printf("Phase Number: %d\n", test_phase);
  test_file.printf("Phase Name: %s\n", phase_name);

  if (test_phase == 2)
  {
    test_file.printf("Power Level: %d%%\n", power_level);
  }

  test_file.printf("Completion Time: %02d:%02d:%02d IST (%d-%02d-%d)\n",
                   hour, minute, second, day, month, year);
  test_file.printf("Duration: %d seconds\n", duration_sec);

  test_file.println("-------------------------------------------------");
  test_file.printf("Mean Induction Voltage: %.3f V\n", mean_ind_voltage);
  test_file.printf("Mean Induction Current: %.3f A\n", mean_ind_current);
  if (test_phase != 2)
  {
    test_file.printf("Mean Magnetron Current: %.3f A\n", mean_mag_current);
  }

  test_file.println("-------------------------------------------------");
  test_file.println("ERROR SUMMARY:");

  // Use global error count if parameter is 0
  uint16_t actual_error_count = (error_count > 0) ? error_count : phase_error_count;
  const char *actual_last_error = (last_error != nullptr && strlen(last_error) > 0) ? last_error : last_error_msg;

  test_file.printf("Total Errors Occurred: %d\n", actual_error_count);

  if (actual_error_count > 0 && actual_last_error != nullptr && strlen(actual_last_error) > 0)
  {
    test_file.printf("Last Error: %s\n", actual_last_error);
  }
  else
  {
    test_file.printf("Status: NO ERRORS\n");
  }

  test_file.println("#################################################\n\n");
  test_file.close();

  // Reset error tracking for next phase
  phase_error_count = 0;
  memset(last_error_msg, 0, sizeof(last_error_msg));
}

void LogLidTestEvent(uint8_t cycle_number, bool is_opening, bool limit_switch_triggered)
{
  if (!useSDCard)
  {
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, NULL);
  time_t ist_time = tv.tv_sec + (5 * 3600) + (30 * 60);
  struct tm *timeinfo = localtime(&ist_time);

  int day = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year = timeinfo->tm_year + 1900;
  int hour = timeinfo->tm_hour;
  int minute = timeinfo->tm_min;
  int second = timeinfo->tm_sec;

  char filename[64] = {0};
  snprintf(filename, sizeof(filename),
           "/log/test_log_%d_%d_%d.txt",
           day, month, (year - 2000));

  File test_file = SD_MMC.open(filename, FILE_APPEND);
  if (!test_file)
  {
    return;
  }

  // Write header only on first event (cycle 1, closing)
  static bool header_written = false;
  if (!header_written && cycle_number == 1 && !is_opening)
  {
    test_file.println("\n=================================================");
    test_file.printf("PHASE 0 START - LID TEST\n");
    test_file.printf("Start Time: %02d:%02d:%02d IST (%d-%02d-%d)\n",
                     hour, minute, second, day, month, year);
    test_file.printf("MAC ID: %s\n", mac_id);
    test_file.printf("Device On Count: %d\n", dev_oncount);
    test_file.println("=================================================");
    test_file.println("Test Cycles (5 open/close cycles):");
    test_file.println("-------------------------------------------------\n");
    header_written = true;
  }

  // Log each event compactly
  test_file.printf("[%02d:%02d:%02d] Cycle %d/5 - %s - Switch: %s\n",
                   hour, minute, second,
                   cycle_number,
                   is_opening ? "OPENING" : "CLOSING",
                   limit_switch_triggered ? "TRIGGERED" : "NOT TRIGGERED");

  test_file.close();

  // Reset header flag when starting a new test sequence
  if (cycle_number == 1 && !is_opening)
  {
    header_written = false;
  }
}

void LogLidTestSummary(uint8_t close_triggered, uint8_t close_not_triggered,
                       uint8_t open_triggered, uint8_t open_not_triggered)
{
  if (!useSDCard)
  {
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, NULL);
  time_t ist_time = tv.tv_sec + (5 * 3600) + (30 * 60);
  struct tm *timeinfo = localtime(&ist_time);

  int day = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year = timeinfo->tm_year + 1900;
  int hour = timeinfo->tm_hour;
  int minute = timeinfo->tm_min;
  int second = timeinfo->tm_sec;

  char filename[64] = {0};
  snprintf(filename, sizeof(filename),
           "/log/test_log_%d_%d_%d.txt",
           day, month, (year - 2000));

  File test_file = SD_MMC.open(filename, FILE_APPEND);
  if (!test_file)
  {
    return;
  }

  // Combined summary format
  test_file.println("\n#################################################");
  test_file.println("#        PHASE 0 SUMMARY - LID TEST             #");
  test_file.println("#################################################");
  test_file.printf("Completion Time: %02d:%02d:%02d IST (%d-%02d-%d)\n",
                   hour, minute, second, day, month, year);
  test_file.printf("Total Cycles Completed: 5\n");
  test_file.println("-------------------------------------------------");
  test_file.printf("Lid Close - Switch Triggered: %d/5\n", close_triggered);
  test_file.printf("Lid Close - Switch NOT Triggered: %d/5\n", close_not_triggered);
  test_file.printf("Lid Open - Switch Released: %d/5\n", open_triggered);
  test_file.printf("Lid Open - Switch NOT Released: %d/5\n", open_not_triggered);

  // Determine test result
  bool test_passed = (close_triggered == 5 && open_triggered == 5);
  test_file.println("-------------------------------------------------");
  test_file.printf("TEST RESULT: %s\n", test_passed ? "PASSED" : "FAILED");
  test_file.println("#################################################\n\n");

  test_file.close();
}

void LogPhaseHeader(uint8_t test_phase, const char *phase_name, uint8_t ind_power, uint8_t mag_power)
{
  if (!useSDCard)
  {
    return;
  }

  struct timeval tv;
  gettimeofday(&tv, NULL);
  time_t ist_time = tv.tv_sec + (5 * 3600) + (30 * 60);
  struct tm *timeinfo = localtime(&ist_time);

  int day = timeinfo->tm_mday;
  int month = timeinfo->tm_mon + 1;
  int year = timeinfo->tm_year + 1900;
  int hour = timeinfo->tm_hour;
  int minute = timeinfo->tm_min;
  int second = timeinfo->tm_sec;

  char filename[64] = {0};
  snprintf(filename, sizeof(filename),
           "/log/test_log_%d_%d_%d.txt",
           day, month, (year - 2000));

  File test_file = SD_MMC.open(filename, FILE_APPEND);
  if (!test_file)
  {
    return;
  }

  // Don't write header for Phase 0 (handled by LogLidTestEvent)
  if (test_phase == 0)
  {
    test_file.close();
    return;
  }

  test_file.println("\n=================================================");
  test_file.printf("PHASE %d START - %s\n", test_phase, phase_name);
  test_file.printf("Start Time: %02d:%02d:%02d IST (%d-%02d-%d)\n",
                   hour, minute, second, day, month, year);
  test_file.printf("MAC ID: %s\n", mac_id);
  test_file.printf("Device On Count: %d\n", dev_oncount);
  test_file.printf("Induction Power: %d%% | Magnetron Power: %d%%\n", ind_power, mag_power);
  test_file.println("=================================================");
  test_file.println("Readings (per second):");
  test_file.println("-------------------------------------------------\n");

  test_file.close();
}

// ==================== RUNTIME SUMMARY ====================
// Tracks actual induction and magnetron run time across all sessions.
// snapshot_ind_secs and snapshot_mag_secs are incremented every second
// inside SM_Func_RecipeCooking() per-second tick while the respective
// device is running. Call UpdateRuntimeSummary() at session end
// (completed or aborted) then reset both snapshots to 0.
// =========================================================

#define RUNTIME_SUMMARY_FILE "/log/runtime_summary.txt"

uint32_t snapshot_ind_secs = 0;
uint32_t snapshot_mag_secs = 0;

void UpdateRuntimeSummary(uint32_t ind_run_seconds, uint32_t mag_run_seconds)
{
  if (!useSDCard)
  {
    Serial.println("[RuntimeSummary] SD card not available - skipping");
    return;
  }

  // ---- Read existing totals ----
  // Track which keys were actually found so we never silently start from 0
  uint32_t total_ind_secs = 0;
  uint32_t total_mag_secs = 0;
  uint32_t session_count  = 0;
  bool found_ind = false, found_mag = false, found_ses = false;

  File rf = SD_MMC.open(RUNTIME_SUMMARY_FILE, FILE_READ);
  if (rf)
  {
    char line[64] = {0};
    while (rf.available())
    {
      int len = 0;
      memset(line, 0, sizeof(line));
      while (rf.available() && len < (int)sizeof(line) - 1)
      {
        char c = rf.read();
        if (c == '\n') break;
        line[len++] = c;
      }
      uint32_t val = 0;
      if      (sscanf(line, "IND_TOTAL_SECS:%lu", &val) == 1) { total_ind_secs = val; found_ind = true; }
      else if (sscanf(line, "MAG_TOTAL_SECS:%lu", &val) == 1) { total_mag_secs = val; found_mag = true; }
      else if (sscanf(line, "SESSION_COUNT:%lu",   &val) == 1) { session_count  = val; found_ses = true; }
    }
    rf.close();

    // If file existed but keys were missing/corrupt, abort — do not overwrite with zeros
    if (!found_ind || !found_mag || !found_ses)
    {
      Serial.println("[RuntimeSummary] WARNING: summary file corrupt or incomplete - aborting write to preserve data");
      return;
    }
  }
  // If file did not exist at all (rf == false), all three stay 0 — this is a fresh start, safe to write

  // ---- Accumulate ----
  total_ind_secs += ind_run_seconds;
  total_mag_secs += mag_run_seconds;
  session_count  += 1;

  // ---- Atomic write: write to temp file first, then rename ----
  // This ensures the original file is never deleted unless the new one is fully written
  #define RUNTIME_SUMMARY_TMP "/log/runtime_summary.tmp"

  SD_MMC.remove(RUNTIME_SUMMARY_TMP);   // clean up any leftover tmp
  File wf = SD_MMC.open(RUNTIME_SUMMARY_TMP, FILE_WRITE);
  if (!wf)
  {
    Serial.println("[RuntimeSummary] ERROR: Could not open temp file for writing");
    return;
  }

  // Machine-readable lines (parsed on next call)
  wf.printf("IND_TOTAL_SECS:%lu\n", total_ind_secs);
  wf.printf("MAG_TOTAL_SECS:%lu\n", total_mag_secs);
  wf.printf("SESSION_COUNT:%lu\n",  session_count);

  // Human-readable block
  uint32_t ind_h = total_ind_secs / 3600;
  uint32_t ind_m = (total_ind_secs % 3600) / 60;
  uint32_t ind_s = total_ind_secs % 60;

  uint32_t mag_h = total_mag_secs / 3600;
  uint32_t mag_m = (total_mag_secs % 3600) / 60;
  uint32_t mag_s = total_mag_secs % 60;

  wf.println("-------------------------------------------");
  wf.println("  DEVICE TOTAL RUNTIME SUMMARY");
  wf.println("-------------------------------------------");
  wf.printf( "  Total Sessions  : %lu\n", session_count);
  wf.printf( "  Induction Total : %02luh %02lum %02lus  (%lu sec)\n", ind_h, ind_m, ind_s, total_ind_secs);
  wf.printf( "  Magnetron Total : %02luh %02lum %02lus  (%lu sec)\n", mag_h, mag_m, mag_s, total_mag_secs);
  wf.println("-------------------------------------------");
  wf.close();

  // Verify temp file was written correctly before replacing the real file
  File vf = SD_MMC.open(RUNTIME_SUMMARY_TMP, FILE_READ);
  if (!vf || vf.size() < 30)
  {
    // Temp file missing or suspiciously small — keep original untouched
    if (vf) vf.close();
    SD_MMC.remove(RUNTIME_SUMMARY_TMP);
    Serial.println("[RuntimeSummary] ERROR: Temp file verification failed - original preserved");
    return;
  }
  vf.close();

  // Temp file is good — now safely replace the real file
  SD_MMC.remove(RUNTIME_SUMMARY_FILE);
  SD_MMC.rename(RUNTIME_SUMMARY_TMP, RUNTIME_SUMMARY_FILE);

  // Serial.printf("[RuntimeSummary] Session #%lu | IND +%lu s (total %lu s) | MAG +%lu s (total %lu s)\n",
  //               session_count, ind_run_seconds, total_ind_secs, mag_run_seconds, total_mag_secs);
}