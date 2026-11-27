#include <Arduino.h>
#include "BLE_Controller.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include <Update.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <WiFi.h>
#include "SPIFFS.h"
#include "pins.h"
#include <SD_MMC.h>
#include "SimpleMenu.h"
#include "Disp_Controller.h"
#include "Audio_Controller.h"
#include "Ind_Controller.h"
#include "time.h"
#include <sys/time.h>
#include "RTClib.h"
#include <ElegantOTA.h>
#include <WebServer.h>
#include <Wire.h>

WebServer *otaServer = nullptr;

#define Low 205
#define Med 175
#define High 140
#define Vhigh 95
#define MAX_RECIPE_FILES 200
#define MAX_RECIPE_FILENAMELENGTH 50
#define totalspiffsbytes 2043000

extern uint16_t Threshold_temp_fry;
extern void Nvs_updatename(char *);
extern bool useSDCard;
extern volatile uint16_t FryStartSecs_Mag;
extern bool flag_FryStartRunning_Ind, flag_FryStartRunning_Mag;
extern bool flag_BleRecipe_delete;
extern char blename[60];
extern RTC_DS1307 rtc;
extern bool flag_StirrerOn;
extern bool flag_FryInMode;
extern uint8_t Stirrer_fwdrun;
extern uint8_t Mag_Power;

extern uint16_t PumpRunSecs, PumpRunSecs_Tick;
extern uint32_t speed_stirrer;
extern bool flag_RecipeSelfromInd;
extern bool flag_RecipeSelfromMag;
extern bool flag_RecipeSelfromBle;
extern uint8_t cur_ingre_sel_index;
extern uint8_t LID_STATUS;
bool device_upld_file = 0;
extern bool Spiffs_write_protected;
bool Spiffs_write_protected_ble = 0;
volatile bool OTA_update = 0, ota_start = 0;
extern int started_on;
extern bool IsDeviceBusy();
bool start_wifi_pending = false;
BLECharacteristic *characteristic;
BLECharacteristic *characteristic_file;
BLEService *service;
bool deviceConnected = false;
extern bool BLE_Connected;
extern bool BLE_StateChanged;
extern volatile bool flag_QuickStartRunning_Ind, flag_QuickStartRunning_Mag;
extern volatile bool flag_BleButtonPressed, flag_BleButLongPressIndDet;
extern bool flag_BleMagPause;
extern bool flag_BleMagStart;
extern bool flag_BleIndPause;
extern bool flag_BleIndStart;
extern uint8_t Quickfrymode;
extern bool flag_BleStatus;
extern bool flag_BleQuickStart_Stop_Mag;
extern bool flag_BleQuickStart_Stop_Ind, flag_BleQuickStart_Start_Mag, flag_BleQuickStart_Start_Ind, flag_BleQuickStart_Start_FRY, flag_BleQuickStart_Stop_FRY;
extern bool flag_BleQuickStart_Pause_FRY;
extern bool flag_BleQuickStart_Resume_FRY;
extern volatile uint16_t QuickStartSecs_Ind, QuickStartSecs_Mag;
extern bool flag_BleProcessTimeChanged_Mag, idle;
extern bool flag_BleProcessTimeChanged_Ind;
extern volatile uint16_t RecipeInstructionSecs_Ind, RecipeInstructionSecs_Mag;
extern int16_t BleProcessTimeValue_Mag;
extern int16_t BleProcessTimeValue_Ind;
extern volatile bool flag_ButIndDet, flag_ButMagDet, flag_ButLongPressIndDet, flag_ButLongPressMagDet;
extern uint8_t recipefiles_count;
extern char recipe_names[MAX_RECIPE_FILES][MAX_RECIPE_FILENAMELENGTH];
extern SimpleMenu MainMenu_Mag[5];
extern SimpleMenu DispMenu_Mag;
extern uint8_t cur_recipe_sel_index;
char BLESendBuf[250] = "";
char bleRead[250] = "";
extern char menu_msg[20];
char audioname[40] = "";
char recipename[40] = "";
extern char ble_recipename[40];
extern bool log_start;
extern bool ble_recvfile;
extern bool list_file;
extern char log_file[30];
extern char WiFi_ssid[50];
extern char WiFi_password[60];
extern char stir_mode[20];
bool flag_ftpserveron = 0;
char filename[80] = "";
bool audioflag = 0;
extern bool list_recipes;
extern bool list_logs;
extern bool readlog_start;
extern char readlog_file[50];
extern volatile bool readlog_cancel_requested;
extern uint8_t Ind_Power;
extern bool test_run;
extern bool delete_log;
extern float pump_health_factor;

extern bool flag_PumpOn;
extern bool flag_PurgeOn;

extern uint16_t mlToDeciSecs(float target_ml, float health_factor);
extern uint16_t mlToDeciSecsRecipe(float target_ml, float health_factor);

extern void PumpStartDeciSecs(uint16_t deci_secs, uint8_t pump_mode);
extern void PumpStop();

#define PUMP_MODE_NORMAL   0
#define PUMP_MODE_PURGE    1

#ifdef FRYING_DEVICE
#define DEVICE_TYPE1 "WF"
#else
#define DEVICE_TYPE1 "NF"
#endif

#ifdef POGO_PIN_USED
#define DEVICE_TYPE2 "WP"
#else
#define DEVICE_TYPE2 "NP"
#endif

#define DEVICE_TYPE3 (useSDCard ? "SD" : "SW")

#ifdef DUBAI_DEVICE
#define LOCATION "DB"
#define VERSION "V5"
#else
#define LOCATION "IN"
#define VERSION "V9"
#endif

#ifdef HW_VERSION_9_9_3
#define HW_VERSION "9.9.3"
#else
#define HW_VERSION "9.9.4"
#endif

#define DATE_CODE "260713"

char FW_version[] = LOCATION "-" VERSION "-" DATE_CODE;
char Date_code[] = DATE_CODE;
static bool file_recv = 0;
bool live_log = 0;
char mac_id[30] = "";
File recfile;
uint8_t data_add[1024] = {0};
uint8_t Last_Pno = 0;
uint16_t writebyte = 0;
size_t rxlen = 0;
char bleReadFile[1024] = "";
uint32_t size_data = 0, write_data = 0;
volatile bool flag_BLEDataRx = 0;
on2cook_parameters on2cook_para;
extern bool fry_stirrer_run;
extern uint16_t fry_power_saving_time;

#ifdef DUBAI_DEVICE
extern bool flag_MagOn;
extern uint8_t Prev_Ind_Power;
#endif

#define SERVICE_UUID         "ab0828b1-198e-4351-b779-901fa0e0371e"
#define CHARACTERISTIC_UUID  "4ac8a682-9736-4e5d-932b-e9b31405049c"
#define CHARACTERISTIC_UUID_FILE "4ac8c682-9736-4e5d-932b-e9b31405049c"

BLEServer *pServer = nullptr;
BLEAdvertising *pAdvertising = nullptr;
static uint32_t gExpectedOtaSize = 0;

// FIX 1: otaStarted is now file-scope so it can be properly reset on each new
//         OTA session (UPLOAD_FILE_START resets it; UPLOAD_FILE_WRITE reads it).
//         Previously it was declared as a local static inside the lambda, meaning
//         a second OTA attempt in the same session would skip the magic-byte scan
//         and write garbage into flash.
static bool otaStarted = false;
void stopBLECompletely();
// -------------------------------------------------------------------------
// WiFi OTA HTTP server
// -------------------------------------------------------------------------

void startWifiOTA()
{
    Serial.println("Starting WiFi OTA...");

    // -------------------------------------------------------------------------
    // CRITICAL: Shut down every peripheral that touches shared memory or
    // interrupts before we start the WiFi AP.  Leaving I2C / encoders / display
    // running while WiFi RF initialises causes stack-smash crashes on ESP32-S3.
    // -------------------------------------------------------------------------

    // Stop I2C buses (display, RTC, sensors all use Wire / Wire1)
    Wire.end();
    Wire1.end();

    // Kill LEDC (stirrer / pump PWM channels) so ISRs don't fire during OTA
    ledcWrite(0, 0); ledcWrite(1, 0);
    ledcWrite(2, 0); ledcWrite(3, 0);

    // Drive the output-enable / strobe lines low so hardware stays quiet
    // (add any chip-select or enable pins your board uses)
    // digitalWrite(YOUR_EN_PIN, LOW);

    // Give the RTOS a moment to let any in-flight ISRs finish
    vTaskDelay(pdMS_TO_TICKS(50));

    stopBLECompletely();   // tears down Bluedroid + bt controller

    // ---- Clean up any previous OTA server instance ----
    if (otaServer != nullptr)
    {
        otaServer->stop();
        delete otaServer;
        otaServer = nullptr;
    }

    // ---- Start soft-AP ----
    WiFi.mode(WIFI_AP);
    WiFi.softAP("ON2COOK_OTA", "12345678");
    delay(2000);   // let the AP beacon settle before starting the server

    Serial.print("AP IP: ");
    Serial.println(WiFi.softAPIP());
    Serial.printf("Free heap before WebServer alloc: %u\n",
                  heap_caps_get_free_size(MALLOC_CAP_8BIT));

    otaServer = new WebServer(80);
    WebServer *srv = otaServer;

    // Health-check endpoint — Android pings this to confirm the server is ready
    // before attempting the firmware POST, avoiding premature upload attempts.
    srv->on("/", HTTP_GET, [srv]()
    {
        srv->send(200, "text/plain", "OTA Ready");
    });

    srv->on("/update", HTTP_POST,

        // FIX 2: Completion handler — sends response then reboots.
        [srv]()
        {
            srv->sendHeader("Connection", "close");

            if (Update.hasError())
            {
                Update.printError(Serial);
                srv->send(500, "text/plain", "FAIL");
            }
            else
            {
                srv->send(200, "text/plain", "OK");
            }

            delay(1000);
            ESP.restart();
        },

        // Upload handler
        [srv]()
        {
            HTTPUpload& upload = srv->upload();

            if (upload.status == UPLOAD_FILE_START)
            {
                Serial.printf("OTA upload start — field:'%s' file:'%s' type:'%s'\n",
                    upload.name.c_str(),
                    upload.filename.c_str(),
                    upload.type.c_str());

                // FIX 1 (continued): Reset the file-scope flag here so a second OTA
                // session in the same power cycle works correctly.
                otaStarted = false;

                if (!Update.begin(UPDATE_SIZE_UNKNOWN))
                {
                    Update.printError(Serial);
                }
            }
            else if (upload.status == UPLOAD_FILE_WRITE)
            {
                uint8_t* buf  = upload.buf;
                size_t   size = upload.currentSize;

                if (!otaStarted)
                {
                    // Scan the incoming chunk for the ESP32 firmware magic byte (0xE9).
                    // Multipart headers arrive in the first chunk(s); we skip everything
                    // before the magic byte so Update.write() receives a clean image.
                    bool found = false;
                    for (size_t i = 0; i < size; i++)
                    {
                        if (buf[i] == 0xE9)
                        {
                            Serial.printf("Magic byte 0xE9 found at offset %u, remaining: %u bytes\n", i, size - i);
                            buf  = buf + i;
                            size = size - i;
                            found = true;
                            otaStarted = true;  // uses file-scope variable — persists across chunks
                            break;
                        }
                    }

                    if (!found)
                    {
                        Serial.println("Skipping chunk — magic byte not yet seen");
                        return;
                    }
                }

                size_t written = Update.write(buf, size);
                if (written != size)
                {
                    Serial.printf("Write mismatch: wrote %u of %u bytes\n", written, size);
                    Update.printError(Serial);
                }
                else
                {
                    Serial.printf("OTA progress: %u bytes written\n", Update.progress());
                }
            }
            else if (upload.status == UPLOAD_FILE_END)
            {
                if (Update.end(true))
                {
                    Serial.printf("OTA Success — total %u bytes\n", upload.totalSize);
                }
                else
                {
                    Update.printError(Serial);
                }
            }
        }
    );

    srv->onNotFound([srv]()
    {
        Serial.println("404: " + srv->uri());
        srv->send(404, "text/plain", "Not found");
    });

    srv->begin();
    Serial.println("HTTP OTA server started on port 80");
}

// -------------------------------------------------------------------------
// BLE teardown helpers
// -------------------------------------------------------------------------

void printDeviceAddress()
{
    const uint8_t *point = esp_bt_dev_get_address();
    for (int i = 0; i < 6; i++)
    {
        char str[3];
        sprintf(str, "%02X", (int)point[i]);
        strcat(mac_id, str);
        if (i <= 4)
            strcat(mac_id, ":");
    }
}

void changename()
{
    if ((strlen(blename)) <= 0)
    {
        char name[60] = {0};
        sprintf(name, "ON2COOK-%s", mac_id);
        esp_ble_gap_set_device_name(name);
    }
    else
    {
        esp_ble_gap_set_device_name(blename);
    }
}

SemaphoreHandle_t btStopDone = nullptr;

void btStopTask(void *arg)
{
    esp_bluedroid_disable();
    esp_bluedroid_deinit();
    esp_bt_controller_disable();
    esp_bt_controller_deinit();
    xSemaphoreGive((SemaphoreHandle_t)arg);
    vTaskDelete(nullptr);
}

void stopBLECompletely()
{
    Serial.println("Stopping BLE completely...");

    if (pAdvertising)
        pAdvertising->stop();

    if (pServer && pServer->getConnectedCount() > 0)
    {
        pServer->disconnect(pServer->getConnId());
        delay(500);
    }

    SemaphoreHandle_t done = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(btStopTask, "btStop", 4096, done, 5, nullptr, 0);

    if (xSemaphoreTake(done, pdMS_TO_TICKS(3000)) != pdTRUE)
    {
        Serial.println("BLE stop timeout — continuing anyway");
    }

    vSemaphoreDelete(done);
    Serial.println("BLE fully stopped");
}

// -------------------------------------------------------------------------
// BLE Server callbacks
// -------------------------------------------------------------------------

class ServerCallbacks : public BLEServerCallbacks
{
    void onConnect(BLEServer *pServer)
    {
        deviceConnected  = true;
        BLE_Connected    = true;
        BLE_StateChanged = true;
    }

    void onDisconnect(BLEServer *pServer)
    {
        deviceConnected  = false;
        BLE_Connected    = false;
        BLE_StateChanged = true;
        pServer->getAdvertising()->start();
    }
};

// -------------------------------------------------------------------------
// Main characteristic callbacks (app commands)
// -------------------------------------------------------------------------

class CharacteristicCallbacks : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *characteristic)
    {
        std::string rxValue = characteristic->getValue();
        strcpy(bleRead, rxValue.c_str());
        Serial.printf("BLE CMD - %s\r\n", bleRead);

        if (strstr(bleRead, "Devicename"))
        {
            char *data = strstr(bleRead, "=") + 1;
            esp_ble_gap_set_device_name(data);
            Nvs_updatename(data);
            characteristic->setValue(bleRead);
            characteristic->notify();
        }
        else if (strstr(bleRead, "DATETIME"))
        {
            char rdata[50] = "";
            char *data = strstr(bleRead, "=") + 1;
            Serial.printf("datetime-%d\r\n", atoi(data));
            rtc.adjust(DateTime(atoi(data)));
            struct timeval tv;
            DateTime time = rtc.now();
            tv.tv_sec  = time.unixtime();
            tv.tv_usec = 0;
            sprintf(rdata, "DATETIME=%d", tv.tv_sec);
            characteristic->setValue(rdata);
            characteristic->notify();
        }
        else if (strstr(bleRead, "ssid"))
        {
            char status[10] = "";
            char *data = strstr(bleRead, "=") + 1;
            strncpy(WiFi_ssid, data, (strstr(data, ",")) - data);
            Serial.println(WiFi_ssid);

            data = strstr(bleRead, "password=") + 9;
            strncpy(WiFi_password, data, (strstr(data, ",")) - data);
            Serial.println(WiFi_password);

            data = strstr(bleRead, "status=") + 7;
            strcpy(status, data);
            Serial.println(status);

            if (strstr(status, "on"))
                flag_ftpserveron = 1;
            else if (strstr(status, "off"))
                flag_ftpserveron = 0;

            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "LOGSTATUS=?"))
        {
            // Treat active READLOG transfer as BUSY also.
            if (IsDeviceBusy() || readlog_start)
            {
                characteristic->setValue("LOGSTATUS=BUSY");
                characteristic->notify();
            }
            else
            {
                characteristic->setValue("LOGSTATUS=IDLE");
                characteristic->notify();
            }
        }
        else if (strstr(bleRead, "livelog="))
        {
            if (strstr(bleRead, "ON"))
                live_log = 1;
            else if (strstr(bleRead, "OFF"))
                live_log = 0;
        }
        else if (strstr(bleRead, "Readlogfile"))
        {
            char *data = strstr(bleRead, "=") + 1;
            strcpy(log_file, data);
            log_start = 1;
            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "listlogfile"))
        {
            list_file = 1;
            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "LISTRECIPES"))
        {
            list_recipes = 1;
            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "LISTLOGS"))
        {
            list_logs = 1;
            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "TEST=RUN"))
        {
            test_run = 1;
            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "DELETE=LOGS"))
        {
            delete_log = 1;
            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "CANCELREADLOG"))
        {
            // App uses this when user closes Sync Logs screen or when timeout happens.
            readlog_cancel_requested = true;
            readlog_start = false;
            memset(readlog_file, 0, sizeof(readlog_file));

            characteristic->setValue("READLOG=CANCELLED");
            characteristic->notify();
        }
        else if (strstr(bleRead, "READLOG="))
        {
            // Never accept another READLOG while one transfer is active.
            // This prevents file data from mixing and prevents multiple READLOG
            // commands from overwriting readlog_file.
            if (readlog_start)
            {
                characteristic->setValue("READLOG=BUSY");
                characteristic->notify();
                return;
            }

            // Optional safety: do not allow log transfer when device is cooking/running.
            if (IsDeviceBusy())
            {
                characteristic->setValue("READLOG=DEVICE_BUSY");
                characteristic->notify();
                return;
            }

            char *data = strstr(bleRead, "=") + 1;
            while (*data == ' ' || *data == '\n' || *data == '\r')
                data++;

            readlog_cancel_requested = false;

            strncpy(readlog_file, data, sizeof(readlog_file) - 1);
            readlog_file[sizeof(readlog_file) - 1] = '\0';

            readlog_start = true;

            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleRead, "DELETE="))
        {
            char *data = strstr(bleRead, "=") + 1;
            char recipePath[100] = "";
            sprintf(recipePath, "/recipe/%s.txt", data);

            bool deleted = false;
            if (useSDCard)
            {
                deleted = SD_MMC.remove(recipePath);
            }
            else
            {
                deleted = SPIFFS.remove(recipePath);
            }

            if (deleted)
            {
                flag_BleRecipe_delete = 1;
                characteristic_file->setValue(bleRead);
                characteristic_file->notify();
                Serial.printf("Deleted recipe from %s: %s\n", useSDCard ? "SD" : "SPIFFS", recipePath);
            }
            else
            {
                characteristic_file->setValue("DELETE_FAILED");
                characteristic_file->notify();
                Serial.printf("Delete failed from %s: %s\n", useSDCard ? "SD" : "SPIFFS", recipePath);
            }
        }
        else if (strstr(bleRead, "COMPLETE"))
        {
            OTA_update = 0;
            ota_start  = false;
            Update.end(true);
            ESP.restart();
            characteristic_file->setValue("ACK");
            characteristic_file->notify();
        }
        else if (strstr(bleRead, "Firmware=?"))
        {
            char data[20] = "";
            sprintf(data, "Firmware=%s", FW_version);
            BLE_SendData(data);
        }
        else if (strstr(bleRead, "STATUS=?"))
        {
            flag_BleStatus = 1;
        }
        else if (strstr(bleRead, "INDPOWER="))
        {
            if (QuickStartSecs_Ind > 10 || flag_FryStartRunning_Ind)
            {
                int8_t indpower = atoi(strstr(bleRead, "=") + 1);
                if (Ind_Power == 0 && indpower == -10)
                    Ind_Power = 0;
                else if (Ind_Power == 10 && indpower == -10)
                    Ind_Power = 10;
                else if (Ind_Power == 100 && indpower == 10)
                    Ind_Power = 100;
                else
                    Ind_Power += indpower;

#ifdef DUBAI_DEVICE
                if (flag_MagOn && Ind_Power > 40)
                {
                    Prev_Ind_Power = Ind_Power;
                    Ind_Power = 40;
                }
#endif
                IndController_SetPower(Ind_Power);
                Display_PrintPower(DISP_IND, Ind_Power);
                char data[50] = "";
                sprintf(data, "INDPOWER=%d", Ind_Power);
                BLE_SendData(data);
            }
        }
        else if (strstr(bleRead, "MAGPOWER="))
        {
            if (QuickStartSecs_Mag > 10 || flag_FryStartRunning_Mag || flag_FryStartRunning_Ind)
            {
                int8_t magpower = atoi(strstr(bleRead, "=") + 1);
                if (Mag_Power == 0 && magpower == -10)
                    Mag_Power = 10;
                else if (Mag_Power == 10 && magpower == -10)
                    Mag_Power = 10;
                else if (Ind_Power == 100 && magpower == 10)
                    Mag_Power = 100;
                else
                    Mag_Power += magpower;

                if (QuickStartSecs_Mag > 10)
                    Display_PrintPower(DISP_MAG, Mag_Power);
                char data[50] = "";
                sprintf(data, "MAGPOWER=%d", Mag_Power);
                BLE_SendData(data);
            }
        }
        else if (strstr(bleRead, "MAG="))
        {
            if (strstr(bleRead, "START"))
                flag_BleMagStart = 1;
            else if (strstr(bleRead, "PAUSE"))
                flag_BleMagPause = 1;
        }
        else if (strstr(bleRead, "IND="))
        {
            if (strstr(bleRead, "START"))
                flag_BleIndStart = 1;
            else if (strstr(bleRead, "PAUSE"))
                flag_BleIndPause = 1;
        }
        else if (strstr(bleRead, "MAGFRYSTART="))
        {
            if (strstr(bleRead, "MAGFRYSTART=START"))
            {
                uint16_t magtime = 0;
                if (strstr(bleRead, ","))
                {
                    magtime = atoi(strstr(bleRead, ",") + 1);
                    FryStartSecs_Mag = magtime;
                    flag_BleMagStart = 1;
                }
            }
            if (strstr(bleRead, "MAGFRYSTART=PAUSE"))
                flag_BleMagPause = 1;
            if (strstr(bleRead, "MAGFRYSTART=RESUME"))
                flag_BleMagStart = 1;
            if (strstr(bleRead, "MAGFRYSTART=STOP"))
                FryStartSecs_Mag = 0;
        }
        else if (strstr(bleRead, "POWERSAVING="))
        {
            uint8_t power_saving = atoi(strstr(bleRead, "=") + 1);
            fry_power_saving_time = power_saving * 60;
            BLE_SendData(bleRead);
        }
        else if (strstr(bleRead, "FRYQUICKSTART="))
        {
            if (strstr(bleRead, "FRYQUICKSTART=START"))
                flag_BleQuickStart_Start_FRY = 1;
            else if (strstr(bleRead, "FRYQUICKSTART=STOP"))
                flag_BleQuickStart_Stop_FRY = 1;
            else if (strstr(bleRead, "FRYQUICKSTART=PAUSE"))
                flag_BleQuickStart_Pause_FRY = 1;
            else if (strstr(bleRead, "FRYQUICKSTART=RESUME"))
                flag_BleQuickStart_Resume_FRY = 1;
        }
        else if (strstr(bleRead, "THRESHOLD="))
        {
            int8_t ble_Threshold = atoi(strstr(bleRead, "=") + 1);
            if (flag_FryStartRunning_Ind)
            {
                Threshold_temp_fry += ble_Threshold;
                if (Threshold_temp_fry < 80)  Threshold_temp_fry = 80;
                if (Threshold_temp_fry > 220) Threshold_temp_fry = 220;
            }
            char data[50] = "";
            sprintf(data, "THRESHOLD=%d", Threshold_temp_fry);
            BLE_SendData(data);
        }
        else if (strstr(bleRead, "MAGQUICKSTART="))
        {
            if (strstr(strstr(bleRead, "="), "START"))
                flag_BleQuickStart_Start_Mag = 1;
            else if (strstr(strstr(bleRead, "="), "STOP"))
            {
                QuickStartSecs_Mag = 0;
                flag_BleQuickStart_Stop_Mag = 1;
            }
            else if (strstr(strstr(bleRead, "="), "PAUSE"))
                flag_BleMagPause = 1;
            else if (strstr(strstr(bleRead, "="), "RESUME"))
                flag_BleMagStart = 1;
        }
        else if (strstr(bleRead, "INDQUICKSTART="))
        {
            if (strstr(strstr(bleRead, "="), "START"))
                flag_BleQuickStart_Start_Ind = 1;
            else if (strstr(strstr(bleRead, "="), "STOP"))
            {
                QuickStartSecs_Ind = 0;
                flag_BleQuickStart_Stop_Ind = 1;
            }
            else if (strstr(strstr(bleRead, "="), "PAUSE"))
                flag_BleIndPause = 1;
            else if (strstr(strstr(bleRead, "="), "RESUME"))
                flag_BleIndStart = 1;
        }
        else if (strstr(bleRead, "INDPROCESSTIME="))
        {
            BleProcessTimeValue_Ind = atoi(strstr(bleRead, "=") + 1);
            flag_BleProcessTimeChanged_Ind = 1;
        }
        else if (strstr(bleRead, "MAGPROCESSTIME="))
        {
            BleProcessTimeValue_Mag = atoi(strstr(bleRead, "=") + 1);
            flag_BleProcessTimeChanged_Mag = 1;
        }
        else if (strstr(bleRead, "STIRRER="))
        {
            if (strstr(strstr(bleRead, "="), "ON"))
            {
                if (flag_FryInMode == 1)
                    fry_stirrer_run = 1;
                flag_StirrerOn = 1;

                if (strstr(strstr(bleRead, ","), "LOW"))
                {
                    speed_stirrer = 205;
                    strcpy(stir_mode, "LOW");
                }
                else if (strstr(strstr(bleRead, ","), "MED"))
                {
                    speed_stirrer = 175;
                    strcpy(stir_mode, "MED");
                }
                else if (strstr(strstr(bleRead, "STIRRER="), "ON,HIGH"))
                {
                    speed_stirrer = 140;
                    strcpy(stir_mode, "HIGH");
                }
                else if (strstr(strstr(bleRead, ","), "VERY_HIGH"))
                {
                    speed_stirrer = 95;
                    strcpy(stir_mode, "VERY_HIGH");
                }
                Stirrer_fwdrun = random(1, 4);
                BLE_SendData("STIRRER=ON");
            }
            if (strstr(strstr(bleRead, "="), "OFF"))
            {
                if (Quickfrymode == 1)
                    fry_stirrer_run = 0;
                flag_StirrerOn = 0;
                speed_stirrer  = 0;
                BLE_SendData("STIRRER=OFF");
            }
        }
        else if (strstr(bleRead, "PUMP="))
        {
            if (strstr(strstr(bleRead, "="), "ON"))
            {
                uint16_t pump_units = 0;

                if (strstr(bleRead, ","))
                    pump_units = atoi(strstr(bleRead, ",") + 1);

                if (pump_units == 1)
                {
                    PumpStartDeciSecs(8.0f, PUMP_MODE_NORMAL);
                }
                else
                {
                    float target_ml = (float)pump_units * 9.5f;
                    uint16_t deci = mlToDeciSecs(target_ml, pump_health_factor);
                    PumpStartDeciSecs(deci, PUMP_MODE_NORMAL);
                }
            }
            else if (strstr(strstr(bleRead, "="), "OFF"))
            {
                PumpStop();
            }
        }
        else if (strstr(bleRead, "recipe"))
        {
            strcpy(ble_recipename, strstr(bleRead, "=") + 1);
            strcpy(on2cook_para.recipename, ble_recipename);
            flag_RecipeSelfromBle = 1;
            BLE_SendData("ACK_command");
        }
        else if (strstr(bleRead, "ingredients"))
        {
            static uint8_t data_prev = 0;
            data_prev = cur_ingre_sel_index;
            uint8_t no = atoi(strstr(bleRead, "ingredients=") + 12);
            if (no == 100)
            {
                data_prev = 0;
                flag_BleButtonPressed = true;
                cur_ingre_sel_index   = 100;
            }
            else if ((no == data_prev) && no == 0)
            {
                if (cur_ingre_sel_index > 0)
                    cur_ingre_sel_index -= 1;
                else
                    flag_BleButtonPressed = true;
            }
            else if (no > data_prev)
            {
                flag_BleButtonPressed = true;
            }
            else
            {
                if (cur_ingre_sel_index > 0)
                    cur_ingre_sel_index -= 1;
            }
            data_prev = no;
            if (no == 100) data_prev = 0;
            BLE_SendData("ACK_command");
        }
        else if (strstr(bleRead, "add_confirm"))
        {
            uint8_t confirm = atoi(strstr(bleRead, "add_confirm=") + 12);
            if (strstr(bleRead, "magTime"))
            {
                char     data[100] = "";
                uint16_t spam      = 0;
                int16_t  mag       = atoi(strstr(bleRead, "magTime=") + 8);
                int16_t  ind       = atoi(strstr(bleRead, "indTime=") + 8);
                if (LID_STATUS == 0)
                {
                    if (mag < 0)
                    {
                        spam = mag;
                        spam = 65536 - spam;
                        if (RecipeInstructionSecs_Mag > spam)
                            RecipeInstructionSecs_Mag -= spam;
                    }
                    else
                    {
                        RecipeInstructionSecs_Mag += mag;
                    }
                }
                if (ind < 0)
                {
                    spam = ind;
                    spam = 65536 - ind;
                    if (RecipeInstructionSecs_Ind > spam)
                        RecipeInstructionSecs_Ind -= spam;
                }
                else
                {
                    RecipeInstructionSecs_Ind += ind;
                }
                Serial.printf("timer = %d %d %d %d\r\n",
                    RecipeInstructionSecs_Ind, RecipeInstructionSecs_Mag, mag, ind);
                delay(11);
                sprintf(data, "magTime=%d,indTime=%d", RecipeInstructionSecs_Mag, RecipeInstructionSecs_Ind);
                BLE_SendData(data);
            }
            else
            {
                idle = 0;
                flag_BleButtonPressed = true;
                BLE_SendData("ACK_command");
            }
        }
        else if (strstr(bleRead, "stop"))
        {
            uint8_t no = atoi(strstr(bleRead, "stop=") + 5);
            if (no == 100)
            {
                flag_BleButLongPressIndDet = 1;
                BLE_SendData("stop=100");
            }
            else
            {
                flag_BleButtonPressed = true;
                BLE_SendData("ACK_command");
            }
        }
        else if (strstr(bleRead, "seconds"))
        {
            uint8_t no = atoi(strstr(bleRead, "seconds:") + 8);
            RecipeInstructionSecs_Mag += no;
            RecipeInstructionSecs_Ind += no;
        }

        memset(bleRead, 0, sizeof(bleRead));
    }
};

// -------------------------------------------------------------------------
// File characteristic callbacks (recipe/audio transfer + OTA handshake)
// -------------------------------------------------------------------------

// VOLATILE: written from BLE RTOS callback, read in loop() on potentially
// a different core. ota_mode is the "park the main loop" flag.
volatile bool ota_requested = false;
// ota_mode is declared in the main .ino and read in loop() — also needs volatile.
// Declare it extern volatile here so BLE_Controller can set it if needed.

class CharacteristicCallbacks_File : public BLECharacteristicCallbacks
{
    void onWrite(BLECharacteristic *characteristic_file)
    {
        std::string rxValue = characteristic_file->getValue();
        rxlen = characteristic_file->getLength();
        memcpy(bleReadFile, rxValue.c_str(), rxlen);
        bleReadFile[rxlen] = 0;

        Serial.printf("BLE FILE RX: %s\r\n", bleReadFile);

        // ---- OTA Phase 1: initial handshake ----
        // Android sends "OTA:true,SIZE:<n>". We reply USE_WIFI then kick off
        // the WiFi AP + HTTP server. ota_requested is set so all subsequent BLE
        // writes are ignored while the WiFi transfer is in progress.
        if (!ota_requested && strstr(bleReadFile, "OTA:") && strstr(bleReadFile, "SIZE:"))
        {
            size_data = atoi(strstr(bleReadFile, "SIZE:") + 5);
            Serial.printf("OTA requested, size=%u bytes\r\n", size_data);

            // Tell Android to switch to WiFi
            characteristic_file->setValue("USE_WIFI");
            characteristic_file->notify();
            delay(500);

            // Send a follow-up ACK so Android's write-completion callback fires
            characteristic_file->setValue("ACK");
            characteristic_file->notify();
            delay(100);

            // Set the flag — loop() will see this (volatile) and call startWifiOTA()
            // from the main task context, which is safe. We must NOT call
            // startWifiOTA() or xTaskCreate here: we are inside a BLE RTOS callback
            // and spawning another task that calls stopBLECompletely() from within
            // the BLE stack causes a double-free / stack-smash crash.
            ota_requested = true;

            return;
        }

        // ---- OTA Phase 2: ignore all BLE writes while WiFi OTA is active ----
        if (ota_requested)
        {
            Serial.printf("BLE write ignored — OTA in progress\r\n");
            return;
        }

        // ---- Recipe file start ----
        if ((strstr(bleReadFile, "\"RECIPE\":")) && (strstr(bleReadFile, "\"SIZE\":")))
        {
            file_recv = 1;

            memset(recipename, 0, sizeof(recipename));
            char *starting = strstr(bleReadFile, "RECIPE") + 9;
            size_t nameLen = strstr(starting, "\"") - starting;
            if (nameLen >= sizeof(recipename))
                nameLen = sizeof(recipename) - 1;
            strncpy(recipename, starting, nameLen);
            recipename[nameLen] = '\0';

            strcpy(ble_recipename, recipename);
            strcpy(on2cook_para.recipename, ble_recipename);

            // Main loop will call openfile(). openfile() chooses SD_MMC or SPIFFS
            // based on useSDCard and opens /recipe/<name>.txt on the active storage.
            ble_recvfile = 1;
        }
        // ---- Audio file start ----
        else if ((strstr(bleReadFile, "\"AUDIO\":")) && (strstr(bleReadFile, "\"SIZE\":")))
        {
            audioflag = 1;
            char *starting = strstr(bleReadFile, "AUDIO") + 8;
            strncpy(recipename, starting, (strstr(starting, "\"")) - starting);
            strcpy(audioname, recipename);
            sprintf(filename, "/audio/%s.mp3", audioname);
            Serial.printf("BLE AUDIO FILE - %s\r\n", filename);

            Spiffs_write_protected_ble = 1;
            if (useSDCard)
                recfile = SD_MMC.open(filename, FILE_WRITE);
            else
                recfile = SPIFFS.open(filename, FILE_WRITE);

            if (!recfile)
                Serial.println("Failed to open audio file for writing");

            memset(bleReadFile, 0, 650);
            characteristic_file->setValue("ACK");
            characteristic_file->notify();
            Spiffs_write_protected_ble = 0;

            memset(audioname,   0, sizeof(audioname));
            memset(recipename,  0, sizeof(recipename));
        }
        // ---- Data packet ----
        else if ((strstr(bleReadFile, "PNO=")) && (strstr(bleReadFile, "DATA=")))
        {
            uint8_t cur_pno = atoi(strstr(bleReadFile, "PNO") + 4);
            memset(data_add, 0, 600);
            Serial.printf("Packet no %d\r\n", cur_pno);

            if (Spiffs_write_protected == 0 && (AudioController_IsPlaying() == false))
            {
                char  *data    = strstr(bleReadFile, "DATA=") + 5;
                size_t datalen = rxlen - (strstr(bleReadFile, "DATA=") - bleReadFile) - 5;
                memcpy(data_add, data, datalen);

                if (Last_Pno != cur_pno)
                {
                    Spiffs_write_protected_ble = 1;
                    Last_Pno   = cur_pno;
                    if (!recfile)
                    {
                        Serial.println("File is not open, cannot write packet");
                        characteristic_file->setValue("ACK_CAN");
                        characteristic_file->notify();
                        return;
                    }

                    writebyte  = recfile.write(data_add, datalen);

                    if (writebyte <= 0)
                        Serial.println("File write failed");

                    memset(bleReadFile, 0, 650);
                    Spiffs_write_protected_ble = 0;
                    characteristic_file->setValue("ACK");
                    characteristic_file->notify();
                }
            }
        }
        // ---- Transfer complete ----
        else if (strstr(bleReadFile, "COMPLETE"))
        {
            if (recfile)
                recfile.close();

            if (audioflag == 1)
            {
                memset(audioname,  0, sizeof(audioname));
                memset(recipename, 0, sizeof(recipename));
            }
            memset(recipename, 0, sizeof(recipename));
            memset(filename,   0, sizeof(filename));

            if (file_recv == 1)
            {
                device_upld_file = 1;
                file_recv = 0;
            }
            Serial.println("File receive completed");
            characteristic_file->setValue("ACK");
            characteristic_file->notify();
        }
    }
};

// -------------------------------------------------------------------------
// BLE initialisation
// -------------------------------------------------------------------------

void Init_BLE()
{
    BLEDevice::init("On2Cook");
    printDeviceAddress();
    changename();

    BLEServer *server = BLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

    service = server->createService(SERVICE_UUID);

    // App communication characteristic
    characteristic = service->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_WRITE |
        BLECharacteristic::PROPERTY_NOTIFY |
        BLECharacteristic::PROPERTY_READ);
    characteristic->addDescriptor(new BLE2902());
    characteristic->setCallbacks(new CharacteristicCallbacks());

    // File transfer characteristic
    characteristic_file = service->createCharacteristic(
        CHARACTERISTIC_UUID_FILE,
        BLECharacteristic::PROPERTY_WRITE |
        BLECharacteristic::PROPERTY_NOTIFY |
        BLECharacteristic::PROPERTY_READ);
    characteristic_file->addDescriptor(new BLE2902());
    characteristic_file->setCallbacks(new CharacteristicCallbacks_File());

    service->start();

    BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();
}

void blestop()
{
    BLEDevice::stopAdvertising();
    service->stop();
}

void blestart()
{
    BLEDevice::startAdvertising();
    service->start();
}

void BLE_SendData(char *data)
{
    if (BLE_Connected)
    {
        characteristic->setValue(data);
        characteristic->notify();
    }
}

void BLE_logupadte(char *data)
{
    characteristic->setValue(data);
    characteristic->notify();
}

void Ble_file(char *data)
{
    if (characteristic_file != nullptr)
    {
        characteristic_file->setValue(data);
        characteristic_file->notify();
    }
}

void BLEController_Task()
{
    if (flag_BLEDataRx)
    {
        flag_BLEDataRx = 0;
        if ((strstr(bleReadFile, "\"RECIPE\":")) && (strstr(bleReadFile, "\"SIZE\":")))
        {
            char recipename[50] = "";
            char *starting = strstr(bleReadFile, "RECIPE") + 9;
            strncpy(recipename, starting, (strstr(starting, "\"")) - starting);

            char filename[40];
            sprintf(filename, "/Masala Maggi.txt");

            recfile = SPIFFS.open(filename, FILE_WRITE);
            if (!recfile)
                Serial.println("Failed to open file for writing");

            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if ((strstr(bleReadFile, "PNO=")) && (strstr(bleReadFile, "DATA=")))
        {
            uint8_t cur_pno = atoi(strstr(bleReadFile, "PNO") + 4);
            if (Last_Pno != cur_pno)
            {
                Last_Pno = cur_pno;
                char *data;
                data = strstr(bleReadFile, "DATA=") + 5;
                size_t datalen = rxlen - (strstr(bleReadFile, "DATA=") - bleReadFile) - 5;

                for (size_t i = 0; i < datalen; i++)
                    recfile.write((uint8_t)data[i]);
            }
            characteristic->setValue("ACK");
            characteristic->notify();
        }
        else if (strstr(bleReadFile, "COMPLETE"))
        {
            recfile.close();
            delay(1000);
            characteristic->setValue("ACK");
            characteristic->notify();
        }
    }
}