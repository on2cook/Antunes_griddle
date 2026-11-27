#include <WiFi.h>
#include <SPIFFS.h>
#include <SD_MMC.h>
#include <FTPServer.h>
#include "FTP_server.h"

extern  char WiFi_ssid[50];
extern  char WiFi_password[60];
extern bool useSDCard;
// Since SPIFFS is becoming deprecated but might still be in
// use in your Projects, tell the FtpServer to use SPIFFS
FS& getFileSystem(bool useSDCard) {
    return useSDCard ? static_cast<FS&>(SD_MMC) : static_cast<FS&>(SPIFFS);
}

FTPServer ftpSrv(getFileSystem(useSDCard));


//ftp server init fucntion
void FTPServer_init(void)
{
  Serial.println(WiFi_ssid);
  Serial.println(WiFi_password);
  WiFi.begin(WiFi_ssid, WiFi_password);

  // bool fsok = SPIFFS.begin();
  // Serial.printf_P(PSTR("FS init: %s\n"), fsok ? PSTR("ok") : PSTR("fail!"));

  // Wait for connection
  while (WiFi.status() != WL_CONNECTED)
  {
    static uint8_t count =0;
    delay(500);
    Serial.printf_P(PSTR("."));
    count++;
    if(count==20)// wait for 10 sec
    {
      count=0;
      return;
    }
  }
  Serial.printf_P(PSTR("\nConnected to %s, IP address is %s\n"), WiFi_ssid, WiFi.localIP().toString().c_str());

  // setup the ftp server with username and password
  // ports are defined in FTPCommon.h, default is
  //   21 for the control connection
  //   50009 for the data connection (passive mode by default)
  ftpSrv.begin(F("ftp"), F("ftp"));
}

void FTPServer_deinit()
{
  WiFi.mode(WIFI_MODE_NULL );
  ftpSrv.stop();
}

enum consoleaction
{
  show,
  wait,
  format,
  list
};

consoleaction action = show;

void FTP_Loop(void)// ftp service handler
{
  // this is all you need
  // make sure to call handleFTP() frequently
  ftpSrv.handleFTP();

  //
  // Code below just for debugging in Serial Monitor
  //
  if (action == show)
  {
    Serial.printf_P(PSTR("Enter 'F' to format, 'L' to list the contents of the FS\n"));
    action = wait;
  }
  else if (action == wait)
  {
    if (Serial.available())
    {
      char c = Serial.read();
      if (c == 'F')
        action = format;
      else if (c == 'L')
        action = list;
      else if (!(c == '\n' || c == '\r'))
        action = show;
    }
  }
  else if (action == format)
  {
    uint32_t startTime = millis();
    if(useSDCard)
    {
    	SD_MMC.begin("/sdcard", true);
    }
    else 
    {
    	SPIFFS.format();
    }
    Serial.printf_P(PSTR("FS format done, took %lu ms!\n"), millis() - startTime);
    action = show;
  }
  else if (action == list)
  {
    Serial.printf_P(PSTR("Listing contents...\n"));
    uint16_t dirCount = ListDir("/");
    Serial.printf_P(PSTR("%d files total\n"), dirCount);
    action = show;
  }
}

uint16_t ListDir(const char *path)
{
  uint16_t dirCount = 0;
  File root;
  if(useSDCard)
  {
  	root = SD_MMC.open(String("/sdcard/") + path);
  }
  else
  {
  	root = SPIFFS.open(path);
  }
  if (!root)
  {
    Serial.println(F("failed to open root"));
    return 0;
  }
  if (!root.isDirectory())
  {
    Serial.println(F("/ not a directory"));
    return 0;
  }

  File file = root.openNextFile();
  while (file)
  {
    ++dirCount;
    if (file.isDirectory())
    {
      Serial.print(F("  DIR : "));
      Serial.println(file.name());
      dirCount += ListDir(file.name());
    }
    else
    {
      Serial.print(F("  FILE: "));
      Serial.print(file.name());
      Serial.print(F("\tSIZE: "));
      Serial.println(file.size());
    }
    file = root.openNextFile();
  }
  return dirCount;
}