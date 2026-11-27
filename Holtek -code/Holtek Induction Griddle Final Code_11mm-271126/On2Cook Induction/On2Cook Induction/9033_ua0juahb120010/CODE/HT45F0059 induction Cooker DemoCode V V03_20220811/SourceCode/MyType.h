/******************************************************************************/
#ifndef	_MY_TYPE_H_
#define	_MY_TYPE_H_

typedef    unsigned char		u8;
typedef    unsigned int 	 	u16;
typedef    unsigned long 	 	u32;	
typedef    unsigned long long 	u64;

typedef    signed char			s8;
typedef    signed int 	 		s16;
typedef    signed long 	 		s32;	
typedef    signed long long 	s64;

typedef    unsigned char		uint8;
typedef    unsigned int 	 	uint16;
typedef    unsigned long 	 	uint32;	
typedef    unsigned long long 	uint64;

typedef    signed char			int8;
typedef    signed int 	 		int16;
typedef    signed long 	 		int32;	
typedef    signed long long 	int64;

#define TRUE    (1)
#define FALSE   (0)

#define ENABLE    (1)
#define DISABLE   (0)

#define ON						1
#define OFF						0


typedef struct {
unsigned char bit0 : 1;
unsigned char bit1 : 1;
unsigned char bit2 : 1;
unsigned char bit3 : 1;
unsigned char bit4 : 1;
unsigned char bit5 : 1;
unsigned char bit6 : 1;
unsigned char bit7 : 1;
}bit_type;

//typedef struct {
//	unsigned char b0 : 1;
//	unsigned char b1 : 1;
//	unsigned char b2 : 1;
//	unsigned char b3 : 1;
//	unsigned char b4 : 1;
//	unsigned char b5 : 1;
//	unsigned char b6 : 1;
//	unsigned char b7 : 1;
//} _bits;

typedef union
{
	struct
	{      
	  u8	error  	:4;
	  u8	NoPan  	:1;
 	  u8	inverse	:3;
	}flagBit;    
	u8 m_data;    
}IH_Status_FLAG; 

typedef union
{
	struct
	{      
	  u8	fan		:1;	
	  u8	beep	:2;		
	  u8	on_off	:1;
	  u8	inverse	:4;
	}flagBit;    
	u8 m_data;    
}ControlSet_Flag;



static volatile bit_type bit_var00 __attribute__ ((at(0x080)));
static volatile bit_type bit_var01 __attribute__ ((at(0x081)));
static volatile bit_type bit_var02 __attribute__ ((at(0x082)));
static volatile bit_type bit_var03 __attribute__ ((at(0x083)));
static volatile bit_type bit_var04 __attribute__ ((at(0x084)));
static volatile bit_type bit_var05 __attribute__ ((at(0x085)));
static volatile bit_type bit_var06 __attribute__ ((at(0x086)));


#define T1mS_event  		bit_var00.bit0
#define bStartPPG			bit_var00.bit1  //PPG Software switch
#define T20mS_event  		bit_var00.bit2
#define T100mS_event  		bit_var00.bit3
#define T500mS_event  		bit_var00.bit4
#define T1S_event  			bit_var00.bit5
#define bPowerState			bit_var00.bit6  //PPG open flag:1
#define bPanDetectedIn		bit_var00.bit7  
//
#define bAD_StartCapture 	bit_var01.bit1  //Mode switch flag...
#define bPowerStepChanged 	bit_var01.bit2  //Power change flag
#define bPowerAdjStart 		bit_var01.bit3  //Power change adjustment bit
#define bErrOverVoltage 	bit_var01.bit4  //Overvoltage flag
#define bErrPowerOff		bit_var01.bit5  //The flag bit that requires shutdown
#define OVP_adj_flag        bit_var01.bit7 //Comparator synchronization to adjust power
//
#define bMachineOnState 	bit_var02.bit0  //Boot flag
#define bPanDetectedOut		bit_var02.bit1  //Pot removal flag
#define bIacCurve			bit_var02.bit2  //Distinguish the current curve flag
#define bProtect68			bit_var02.bit3  //IGBT over 68°C flag (working for a period of time, reducing power)

#define b100ms_Updata			bit_var03.bit3  //100mS to limit power
#define bRlbfTemp			bit_var03.bit5  //Save the state of the _RLBF bit
#define bOverCurrentHW_RE	bit_var03.bit6  //Backup overcurrent flag
//
#define bErrPAD_Otemper_ForOn 	     bit_var04.bit0 //
#define bErrIGBT_Otemper_ForOn 		 bit_var04.bit1 //
////--------------------CS ??------------------------
#define bErrPAD_Otemper	       		 bit_var04.bit6 //Cookware over-temperature flag
#define bErrIGBT_Otemper 	         bit_var04.bit7 //IGBT over temperature flag
//
#define bSurgeHW 					bit_var05.bit0  //Surge detected flag
#define bOverCurrentHW 				bit_var05.bit1  //Overcurrent flag
#define bOverVoltageHW				bit_var05.bit2	//IGBT back pressure flag
#define bIgbtNtcError				bit_var05.bit3  //IGBT NTC error
#define bPadNtcError	     		bit_var05.bit4  //Pot NTC error
#define bErrUnderVoltage 			bit_var05.bit6  //Low voltage flag
#define bErrOverCurrent 			bit_var05.bit7  //ADC sampling current overcurrent
////--------------------CS ??end---------------------
//


//**************************************
//			Constant Define 
//**************************************

#define c_PanDetectPulseTH		12		//5	//15	//3	//12
#define PAN_DET_TIMER_100MS 	10 		//		//10x100mS = 1.0 sec    
#define c_NoPanDetectedOff		30		//20x30x100mS = 60 sec
//
////---------------------------------------------------------------------

#define c_ErrRecoveryTime		3		//Second
#define c_IIC_Timeout			50		// x 20mS   1 sec=20 x 50



#define V_TOLERANCE  0 //There is a big difference between the power and no-load voltage AD value when loaded
#define c_AD_70V	(36-V_TOLERANCE)
#define c_AD_75V	(38-V_TOLERANCE)
#define c_AD_80V	(41-V_TOLERANCE)
#define c_AD_90V	(46-V_TOLERANCE)
#define c_AD_100V	(51-V_TOLERANCE)
#define c_AD_110V	(56-V_TOLERANCE)
#define c_AD_120V	(62-V_TOLERANCE)
#define c_AD_130V	(67-V_TOLERANCE)
#define c_AD_140V	(72-V_TOLERANCE)
#define c_AD_145V   (74-V_TOLERANCE)
#define c_AD_150V	(77-V_TOLERANCE)
#define c_AD_160V	(83-V_TOLERANCE)
#define c_AD_170V	(88-V_TOLERANCE)
#define c_AD_180V	(93-V_TOLERANCE)
#define c_AD_185V	(95-V_TOLERANCE)

#define c_AD_190V	(98-V_TOLERANCE)
#define c_AD_195V	(100-V_TOLERANCE)
#define c_AD_200V	(106-V_TOLERANCE)
#define c_AD_205V	(108-V_TOLERANCE)
#define c_AD_210V	(112-V_TOLERANCE)
#define c_AD_215V	(114-V_TOLERANCE)
#define c_AD_220V	(117-V_TOLERANCE)
#define c_AD_225V	(119-V_TOLERANCE)
#define c_AD_230V	(121-V_TOLERANCE)
#define c_AD_235V	(125-V_TOLERANCE)
#define c_AD_240V	(128-V_TOLERANCE)


#define c_AD_245V	(130-V_TOLERANCE)
#define c_AD_250V	(132-V_TOLERANCE)
#define c_AD_260V	(138-V_TOLERANCE)
#define c_AD_270V	(143-V_TOLERANCE)
#define c_AD_275V	(145-V_TOLERANCE)
#define c_AD_285V	(150-V_TOLERANCE)


////---------------------------------------------------------------------

#define	c_T_PAD280	246	
#define	c_T_PAD260	236
#define c_T_PAD240	208
#define c_T_PAD235	195
#define	c_T_PAD175	188
#define	c_T_PAD170	184	
#define	c_T_PAD167	181	
#define	c_T_PAD160	149
#define	c_T_PAD155	119
#define	c_T_PAD150	116
#define	c_T_PAD148	108
#define	c_T_PAD130  101
#define	c_T_PAD110  92
#define	c_T_PAD108	88
#define	c_T_PAD105  82
#define	c_T_PAD100  45
#define	c_T_PAD90	35
#define	c_T_PAD60   22
#define	c_T_PAD40	17
//
#define c_OvertemperCnt 	5
//---------------------------------------------------------------------
//IGBT??AD??(10K??)
                     
#define c_T_IGBT110	 84
#define c_T_IGBT105	 20
#define c_T_IGBT100  100
#define c_T_IGBT88	35
#define c_T_IGBT85	131  //176  
#define c_T_IGBT83	30
#define c_T_IGBT78	145
#define c_T_IGBT68	166//105//187//		155//166		//Reduce power temperature
#define c_T_IGBT65	171
#define c_T_IGBT63	176
#define c_T_IGBT52	196
#define c_T_IGBT50	199


//#define c_T_IGBT50	215
//#define c_T_IGBT45	220

//
//
////---------------------------------------------------------------------
////NTC abnormal AD value upper and lower limits
#define c_NTC_OPENCIRCUIT  	253
#define c_NTC_SHORTCIRCUIT 	3
//
#define c_NTC_TIMEOUT 		10
//					  	
////---------------------------------------------------------------------
////Current AD value constants
//
#define c_AD_MinCur		5 //20	//35			//org:0x57  => 45
//
////--------------------------------------------------------------------
//// Surge protection constants
//#define c_SurgeCnt		4
//#define c_SurgeDelay	40
//
////---------------------------------------------------------------------
//#define c_FanTrouble    250
//
//
//// PanMoveOut
#define  cMoveOut_TH	100	
//#define  OffCurrent_TH	c_AD_MinCur
//
////---------------------------------------------------------------------
//// Protection constants
#define c_OverVoltageCnt_TH 	10
#define c_UnderVoltageCnt_TH 	10
#define c_OverCurrentCnt_TH 	2
//#define c_OvertemperCnt_TH 	    5//10
//
////-------------------------------

//
////----------???----------
#define   c_5Min       60*5     //
//
//
////---------------------------------------------------------------------
////	Target Power Compare Tolerance									

//
//////==== Countinuous Power ======

#define c_PowStep_OFF	0	

//
////---------Common protection, parameter adjustment---------------------------
#define c_MaxVol	c_AD_270V		//Overpressure
#define c_MinVol	c_AD_150V		//Undervoltage
//
//
//
#define  c_T_PAD_OTEMP 		c_T_PAD175   	//test:c_T_PAD60		
#define  c_T_PAD_OTEMP1 	c_T_PAD175  		//c_T_PAD160   		
#define  c_T_PAD_RECOVER    c_T_PAD60	  	//test:c_T_PAD60+5	    
//

//
#define c_AD_MaxCurrent		270//13.5A		Overcurrent  9A=180 20220517
//
#define c_T_IGBT_POWERDROP  c_T_IGBT88     //                       Reduce power IGBT temperature value
#define c_T_IGBT_POWERDROP1 c_T_IGBT83    //                        Recovery power, IGBT temperature value
//
#define c_T_IGBT_OTEMP 		c_T_IGBT105	//c_T_IGBT105    	//TESE:c_T_IGBT52        
#define c_T_IGBT_RECOVER    c_T_IGBT65	//c_T_IGBT65		//TEST:c_T_IGBT52+8	     
////#define c_PowStepMax	(1500/20)		//1500	//3500/20		//150	//20;
////#define c_PowStepMin	(800/20)

//***********************???*********************//


//////-----------------------------------------------------------











#endif
/******************************************************************************/