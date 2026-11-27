#ifndef _BEEP_FAN_DCF_H_
#define _BEEP_FAN_DCF_H_
//#include "HT45F0058.h"
// beep ºÍfan Reuse attention to switch conflicts
// =========beep
void Beep_Init();
void Beep_Task(); //20ms

//#define BEEP_DRC _pbc1
//#define BEEP_DR  _pb1
	
	
#define BEEP_ON()		  {_pcken = 1;_pckd  = 1;_pckpol = 1;}	//f=8M/2048=4khz	/*BEEP_DR=1 */	//pck enable		/*	_pwm=0b10000000	//	;AC=0,DC=32 ;fpwm=(fsys/32)/64,duty=50%*/
#define BEEP_OFF() 		  {_pcken = 0;_pckd = 0;_pckpol = 0;}	/*BEEP_DR=0*/	//pck disable  /*_pwm=0b00000000	//	;AC=0,DC=0 ;fpwm=(fsys/32)/64,duty=0%*/
#define BEEP_OFF1() 	  {_pcken = 0;_pckd = 0;_pckpol = 1;}	/*BEEP_DR=0*/	//pck disable  /*_pwm=0b00000000	//	;AC=0,DC=0 ;fpwm=(fsys/32)/64,duty=0%*/
// =========fan
//#define fan_drc  	_pcc2
#define FAN_ON()  		{_pcken = 0;_pckd  = 0;_pckpol = 1;}			// 
#define FAN_OFF()   	{_pcken = 0;_pckd  = 0;_pckpol = 0;}	//PCK DISABLE ,OUTPUT L  // _pbc4=0,_pb4=0



extern volatile u8 Beep_Cmd;



void Beep_Fan_Dcf_Init();
void Beep_Task(); //20ms


#endif