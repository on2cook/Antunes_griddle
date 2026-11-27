#ifndef _PROTECTION_H_
#define _PROTECTION_H_





extern volatile u8 OverVoltageCnt,UnderVoltageCnt,OverCurrentCnt; 
extern volatile u8 ErrRecoveryTimer;
extern volatile u8 IGBTOverVoltageCnt;
extern volatile u8 OverPADtemper_Cnt,OverPADtemper_Cnt1;
extern volatile u8  ucOverI_S_Cnt;  
extern volatile u8  ucNtc_HotTIME;  
extern volatile u16 uiOvertemperCnt68;   
extern volatile u16 u16ErrorBuf;



void  ProtectWithAD_Task();
void Ntc_Detect();
void ISR_CP2CP3_INIT();
void OverCurrentHW_Cnt();
void OverTEMP_PowerDrop();
void ProtRecoverySlow();  
void Surge_Protect();


typedef struct 
	{
	    u8 Trigger 				:1;
	    u8 HW_Approach 			:1;
	    u8 PowerControl			:1;
	    u8 HW_Approach_Disable 	:1;
	} HW_State;
	typedef union 
	{
	    HW_State bits;
	    u8 Mdata;
	} HW_State_type;
extern  volatile HW_State_type  HW_State_type1;

extern  volatile u16 u16ErrorBuf ;

#endif