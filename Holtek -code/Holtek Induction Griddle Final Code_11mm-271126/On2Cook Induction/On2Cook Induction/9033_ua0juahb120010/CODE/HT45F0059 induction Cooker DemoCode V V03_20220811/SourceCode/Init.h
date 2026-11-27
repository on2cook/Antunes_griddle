#ifndef	_INIT_H_
#define	_INIT_H_
void  ClearMemory();

//ram test value ,there are should be defined in different area
extern u8 ucRamTest1;
extern u8 ucRamTest2;
extern u8 ucRamTest3;
extern u8 ucRamTest4;
extern u8 ucRamTest5;

void Ram_Test();
#endif