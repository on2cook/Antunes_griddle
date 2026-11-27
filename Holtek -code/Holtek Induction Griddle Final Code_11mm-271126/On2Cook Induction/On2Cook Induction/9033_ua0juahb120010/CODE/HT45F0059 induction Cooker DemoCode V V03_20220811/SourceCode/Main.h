
#ifndef _MAIN_H_
#define _MAIN_H_

//#define PPG_Debug 1
//#define PPG_Debug_Init 60




void ClearMemory();
void System_Init();
void IO_Init();
void RamTest_Init();
void VarInit();
void Test_Detect();
void Debug_Code();
void I2C_Print(char *data);

#endif