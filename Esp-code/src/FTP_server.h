#include <Arduino.h>

void FTPServer_init(void);

void FTPServer_deinit(void);

void FTP_Loop(void);

uint16_t ListDir(const char *path);