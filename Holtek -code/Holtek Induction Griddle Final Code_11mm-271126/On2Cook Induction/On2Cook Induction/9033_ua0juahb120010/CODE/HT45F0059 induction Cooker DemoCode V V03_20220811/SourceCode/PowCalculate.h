#ifndef _POWCALCULATE_H_
#define _POWCALCULATE_H_


////Power calculation
////-------
#define c_A1a   4//26//38  	//The first intercept start value 

#define c_A1b	90//77   //
//------
#define c_C1a 	26//26//38//31///34//28//23//22	
#define c_C1b 	21//28//38//31//34//28//23//22   //
//------
#define c_C2a	44//884//854//823//1628//1628    //1672//1623//1309//
#define c_C2b	2300//884//854//823//1628//1628    //1672//1623//1309//
//
#define	c_PowerChangeDebTH		6//4		// 5(100mS) = 0.3S
#define c_PowerBigChange		200//200
//

////---------------------------------------------------------------------
////	Target Power Compare Tolerance									
#define LO_TOR	8
//#define HI_TOR	30




extern volatile u16 VAC1, VAC2;
extern volatile u16 PowerIV;
extern volatile u32 Pow_F256;
extern volatile u32 VAC2_32,AD_Vac32;
extern volatile u8 IAC;

extern volatile u8 PowerStep;
extern volatile u8 PowTolerance;
extern volatile u16 TargetPower;

extern volatile u8 PowerChgDebCntN;
extern volatile u8 PowerChgDebCntP;
extern volatile u16 PPGTA_copy;
extern volatile u16 PPGTC_copy;

//--------LowPow--------
extern volatile u8 Statu_LowPow_Work,ovp_cnt,ovp_end_cnt;
extern volatile u16	lowPowTimeCnt;
extern	volatile u16	/*lowPowCycleTimeCnt,*/lowPowOutTimeCnt;
extern  volatile u8		lowPowStopCnt;
extern volatile bit	LowPowerADJ_flag;
//-----------------------ppg2------------//
//#define OvpTriLowPow900Time 	0;
//#define OvpTriLowPow900Time_2 	(23);		//23*100us			+81
//#define OvpTriLowPow900Time_3 	(46);		//22+34=56
//#define OvpTriLowPow900Time_4 	(100);	//56+34=90
//#define	OvpTriLowPow900Time_5	(130);	//90+36=130(fix stable 13ms)
//#define OvpTriDelay				8;		//unit ms

//---------------------test--------------------//
#define OvpTriLowPow900Time 	0;
#define OvpTriLowPow900Time_2 	(15);		//15*150us			(12);		第一阶段宽度2.25ms
#define OvpTriLowPow900Time_3 	(27);		//22+34=56			(20);		第二阶段宽度1.8ms
#define OvpTriLowPow900Time_4 	(67);	//56+34=90				(50);		第三阶段宽度6ms
#define	OvpTriLowPow900Time_5	(88);	//90+36=130(fix stable 13ms)	(70);第四阶段宽度3.15ms
#define OvpTriDelay				8;		//unit ms

//#ifdef lowPow120W
//	{	
//		lowPowOutTimeCnt=(110/1.5);	
//		lowPow120W=0;
//	}					
//#endif
//#ifdef lowPow300W	//300W
//		{	
//			lowPowOutTimeCnt=(210/1.5);	
//			lowPow300W=0;
//		}
//#endif
//#ifdef	lowPow600W	//600W
//		{	
//			lowPowOutTimeCnt=(510/1.5);	
//			lowPow600W=0;
//		}
//#endif
//#ifdef	lowPow900W	//900W
//		{	
//			lowPowOutTimeCnt=(810/1.5);	
//			lowPow900W=0;
//		}
//#endif

void lowPowControl();
void	lowPowFunInit();
//void isrLowPowFunInit();
void lowPowFunOff();




void PowerCalculation_Init();

void PowerCalculation1();
void PowerCalculation2();
void  TartgetPowerInit();
u16  Power_Cutdown();    ////limit the power
void  PowerControl();	

void PowerControl_Task();



extern  volatile u8 PowerStep; 

#endif