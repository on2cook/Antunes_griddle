#include"Include.h"

u8 ucRamTest4=0x55;
void System_Init();
void IO_Init();
void VarInit();
void Ram_Test_Init();


void  ClearMemory()
{
	_mp0=0x80;
	for(_tblp=0;_tblp<128;_tblp++)
	{
		_iar0=0;
		_mp0++;
	}
    _mp1h = 0x01;
    _mp1l = 0x80;
	for(_tblp=0;_tblp<128;_tblp++)
	{
		_iar1=0;
		_mp1l++;
	}
}

void System_Init()
{
	_scc = 0x00;  //Set the system clock to 16MHz
	IO_Init();
	Ram_Test_Init();  //Test RAM initialization
	Timer0Initial();
	Timer2Initial();
	IGBT_Off();      //Turn off IGBT
	ADC_Init();      //ADC initialization
	CMP_OPA_Init();  //Amplifier and comparator initialization
	ISR_CP2CP3_INIT();       //Comparator interrupt initialization
	PowerCalculation_Init(); //Power calculation curve initialization
	Beep_Fan_Dcf_Init();     //Buzzer and fan initialization
	IIC_Init();
	PPG_CONFIG();
	VarInit();       //Variable initialization  
 // 

}
void IO_Init()
{
   _pas07 = 0;  //select PA3 as CPOP
   _pas06 = 1; 	
   _pas05 = 0;  //select PA2 as IO
   _pas04 = 0; 	
   _pas03 = 0;  //select PA1 as OPOUT
   _pas02 = 1; 	 
     
   _pas17 = 1;  //select PA7 as  AN5
   _pas16 = 0; 
   _pas15 = 0;  //select PA6 as  CP2N
   _pas14 = 1;
   
   _pas13 = 1;  //select PA5 as  PPG2
   _pas12 = 1;
//   _papu5=0;
   
   	
   _pas11 = 1;  //select PA4 as  AN4
   _pas10 = 0;	    
 
   _pbs07 = 0;  //select PB3 as  CP0N
   _pbs06 = 1;
   _pbs05 = 1;  //OVP0I1&AN1
   _pbs04 = 1;	 
   _pbs03 = 0;  //select PB1 as  PCK
   _pbs02 = 1;  
   _pbs01 = 0;  //select PB0 as  OP0INN
   _pbs00 = 1; 

#ifdef UART_ASCII
	//DEBUG  pb4 as uart TX
   _pbs11 = 0;  //select PB4 as  PB4
   _pbs10 = 0; 
#else  
   //
   _pbs11 = 1;  //select PB4 as  AN3  1
   _pbs10 = 0;  
 //  _pbc4=0;
#endif
}

void VarInit()
{
  
	PanMoveInDet=1;
	AD_Vac=c_AD_215V;
	////---- Power Control ----
	bPowerStepChanged=1;
	PowerStep=c_PowStep_OFF;
	PPGTA_copy=c_InitPPGT;//c_MaxPPGT;	//smallest pulse
    PanDetPulseCnt=250;
    PowerIV=0;   		
}

void Ram_Test_Init()
{
	ucRamTest1=0x55;
	ucRamTest2=0x55;
	ucRamTest3=0x55;
	ucRamTest4=0x55;
	ucRamTest5=0x55;	
}

void Ram_Test()
{
	if(0x55!=ucRamTest1 || 0x55!=ucRamTest2||\
	   0x55!=ucRamTest3 || 0x55!=ucRamTest4||\
	   0x55!=ucRamTest5)	
	{
		while(1)		
		GCC_NOP();
	}
		
}