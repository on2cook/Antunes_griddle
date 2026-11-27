#include"Include.h"


static volatile u8 Line_K1 __attribute__((at(0x180)));
static volatile u8 Line_K2 __attribute__((at(0x181)));
static volatile u16 Line_B1 __attribute__((at(0x182)));
static volatile u16 Line_B2 __attribute__((at(0x184)));



volatile u16 VAC1, VAC2;
volatile u16 PowerIV;
volatile u32 Pow_F256;
volatile u32 VAC2_32,AD_Vac32;
volatile u8 IAC;

volatile u8 PowerStep=60;
volatile u8 PowTolerance;
volatile u16 TargetPower;

volatile u8 PowerChgDebCntN;
volatile u8 PowerChgDebCntP;
volatile u16 PPGTA_copy;
volatile u16 PPGTC_copy;

//low power  function define

//void isrLowPowFunInit();
//void lowPowFlagCheck();
//volatile u16	lowPowCycleTimeCnt,lowPowOutTimeCnt;
//volatile u16	lowPowTimeCnt;
//volatile u16	lowPowCycleTimeTemp,lowPowOutTimeTemp;
//volatile bit F_IHInitCmplet;
//volatile bit  F_LOWPOWER=0;

const u8 PowerVad_Tab[10]=       {c_AD_170V,c_AD_180V,c_AD_190V,c_AD_200V,c_AD_210V,c_AD_220V,c_AD_230V,c_AD_240V,c_AD_250V,c_AD_260V};   //170~260
//const u16 TargetPower_LimitTab[10]={1000, 1000 , 1300, 1500, 1500, 1500,1500 ,1300 ,1000,1000 };		//???
const u16 TargetPower_LimitTab[10]={1200, 1500 , 1900, 2000, 2200, 2200,2000 ,1900 ,1700,1500 };		//???
void PowerCalculation_Init()
{
	Line_K1=c_C1a;
	Line_B1=c_C2a;
	
	Line_K2=c_C1b;	
	Line_B2=c_C2b;
}
void PowerCalculation1()
{
	AD_Vac32=AD_Vac;
	if (AD_Iac< c_A1b)  
	{
		VAC1=AD_Vac * Line_K1;
		VAC2_32=AD_Vac32*Line_B1;//
		bIacCurve=0;             //???????
	} 
	else
	{
		VAC1=AD_Vac * Line_K2;//
		VAC2_32=AD_Vac32 * Line_B2;//
		bIacCurve=1;	
	}
	VAC2=(VAC2_32>>8);	
}

void PowerCalculation2()
{
		
	if (AD_Iac<c_A1b) 
	{		
		if (AD_Iac<=c_A1a)	//min. current
			IAC=0;
		else
			IAC=AD_Iac-c_A1a;	
	} 
	else
	{
		IAC=AD_Iac-c_A1b;		
	}		
	Pow_F256 = VAC1;
	Pow_F256 = (Pow_F256 * IAC)>>8;

			PowerIV=Pow_F256+VAC2;
}


volatile  u16 LimTargetPower = 300;
volatile  u8 Pan_Offset_Var=0;
void  PowerControl()//every 100mS
{
//	static  u16 LimTargetPower;
//	static u8 Pan_Offset_Var=0;
	if (bPowerStepChanged==1)
	{
		bPowerStepChanged=0;
		if (PowerStep>POWER_STEP_MAX) 	//power MAX
		{
			PowerStep=POWER_STEP_MAX;
		}
		if(PowerStep>=POWER_STEP_MIN )  //1000W ????
		{
				F_LOWPOWER=0;
			PowTolerance=LO_TOR;   
			TargetPower=PowerStep*20;	//(PowerStep<<4)+(PowerStep<<2);	//PowerStep*20	
		}
		if(PowerStep<POWER_STEP_MIN)
		{
			TargetPower=PowerStep*20;

		}
	}


	b100ms_Updata=~b100ms_Updata;
	if(1==b100ms_Updata)
	{				
		LimTargetPower=Power_Cutdown();    ////limit the power
//		Power_Test = LimTargetPower;
	}
		
	if ( PowerIV > 0)
	{
		if(F_LOWPOWER==0||LowPowerADJ_flag==1)
		{
			if (PowerIV > (LimTargetPower+Pan_Offset_Var+PowTolerance)) 
		    {
		    	PowerChgDebCntP++; PowerChgDebCntN=0;
		    }
			else if (PowerIV < (LimTargetPower+Pan_Offset_Var-PowTolerance))
		    {
		    	PowerChgDebCntN++; PowerChgDebCntP=0;
		    }
			else
			{	
				PowerChgDebCntP=0;
				PowerChgDebCntN=0;			
			}	
		
			if (PowerChgDebCntP > c_PowerChangeDebTH) 
			{
					PowerChgDebCntP=c_PowerChangeDebTH;//c_PowerChangeDebTH;
					if (PowerIV>(LimTargetPower+c_PowerBigChange))
						PPGTA_copy+=6; // - power
					else	
						PPGTA_copy++;  // - power
					bPowerAdjStart=1;	
					
			} 
			else if (PowerChgDebCntN > c_PowerChangeDebTH) 
			{
					PowerChgDebCntN=c_PowerChangeDebTH;//c_PowerChangeDebTH;
					
					if (PowerIV<(LimTargetPower-c_PowerBigChange))
						PPGTA_copy-=6; // + power
					else	
						PPGTA_copy--;  // + power
						bPowerAdjStart=1;	
						
			}
		}
	}	
}


//#ifdef  POWER_CUTDOWN
//////-----limit the power-------------
//////-----input the AD_Vac---------
 u16  Power_Cutdown()    ////limit the power
{
	volatile u8 i=0,i_Copy=0;
	volatile u16 TargetPower_Temp=0;
	
	for(i=9;i>0;i--)  //????????
	{
		if(AD_Vac>PowerVad_Tab[i])
		{
			i_Copy=i;
			break;
		}	
	}	
	if(TargetPower>(TargetPower_LimitTab[i_Copy]) )   //????,????
	{		
		TargetPower_Temp=TargetPower_LimitTab[i_Copy];
	}
	else
	{
		TargetPower_Temp=TargetPower;
	}
	////?????,20151221 
//	#ifdef OVER_POWER_DEAL			
	if(1==bProtect68)
	{
		if(TargetPower_Temp>1500)   // ?? IGBT???????1300W,????
		{		
			TargetPower_Temp=1500;
		}
	}
//	#endif	
	return TargetPower_Temp;
}
//#endif



void PowerControl_Task()
{
	
	if ((bMachineOnState==ON)&&(CookMode!=0))
	{
		if (bPowerState==1)	//IGBT is on
		{
			if (StartWorkCount<200) 
			{
				StartWorkCount++;	//for under current timer check	
			}		 
			if ((StartWorkCount>5) /*&& (PowerIV>0)*/)
			{
				PowerCalculation1();
				PowerCalculation2(); //every 100mS ????				   	   
				PowerControl();	    //????
			}
		}
		else
		{
				StartWorkCount=0;	
				PowerIV=0;						
		}	
	}
	else
	{
		StartWorkCount=0;
	}	
}
