#include "Include.h"

u8 ucRamTest5=0x55;

volatile u8 PanMoveInDet;
volatile u16 Ichanged;       //Difference of shifting current
volatile u8  StartWorkCount;
volatile u8 last1IAC, last2IAC; 

volatile u8 PanDetPulseCnt;
volatile u8 NoPanDetectedCnt;

const u8 OffCurrent_Tab[3]={ 25 , 10, 5 };

void  StartPanDetect()
{
	PanMoveInDet=PAN_DET_TIMER_100MS;
	IGBT_Off();
//	Statu_LowPow_Work=0;
 //	F_LOWPOWER=0;

}
void  PanDetTrigger()
{
	if ((PanMoveInDet==0)&&(bPowerState==0)&&(bErrPowerOff==0))
	{
		StartPanDetect();	
	}
}
void  PanMoveOutDetect() //run every 20mS
{
	static u8 OffCurrent_Cnt=0;
	u8	OffCurrent_TH=0;
	if ((bMachineOnState==ON)&&(CookMode!=0))  //
	{
			if ((bPowerState==1) && (StartWorkCount> 25)) 
			{
				if(PowerStep>=30)
				{
					OffCurrent_TH=OffCurrent_Tab[0];
						
				}
				else if(PowerStep>=15)
				{
					OffCurrent_TH=OffCurrent_Tab[1];	
				}
				else if(PowerStep>=6)
				{
					OffCurrent_TH=OffCurrent_Tab[2];	
				}
				
				//for Testing 
				char data[3] = "";
				data[0] = 0xAE;
				data[1] = AD_Iac + 1;
				I2C_Print(data);
				
				if (AD_Iac<OffCurrent_TH)  //c_AD_MinCurr=20
				{ 
					OffCurrent_Cnt++;
					if(OffCurrent_Cnt>8)  //8*20ms=160ms
					{
						//for Testing 
						char data[3] = "";
						data[0] = 0xAC;
						data[1] = AD_Iac;
						I2C_Print(data);
				
						OffCurrent_Cnt=0;
						StartPanDetect();
						bPanDetectedOut=1;	
						
//						Statu_LowPow_Work=0;	
					}
				
				}
				else
				{
					OffCurrent_Cnt=0;
					
				}
			}
			
//			if(1==bPanDetectedOut)
//			{
//				Statu_LowPow_Work=0;
//			}
//			else
//			{
//				if(1==F_LOWPOWER)
//				{
//					Statu_LowPow_Work=1;
//				}
//			}
	}




}

u8 PanDetCounter = 0;
u8 SBR_PANDET()  //Inspection pot count
{
	u8 v_IntCnt = 0;
	volatile bit v_buf2 = 0;
	u8 i;
	if(_c2cmpop == 1) //No surge detected, pot inspection, no pot inspection when there is a surge
	{	
	   _emi = DISABLE;
	   
	   _ppgta8 = 1;	   
	   
	   _ppgta = c_PAN_DETECT_PPGTA;
 
	   _ppgc0 = 0b10100010;	//0xa2; //Start PPG, enable comparator 2 and 3 to stop PPG counting
	   
	   //for testing 
	   //_ppgpc = 0b10101010;
	   //_ppgc0 = 0b10000010;
	   //
	   
	   while(_pst == 1); //Wait PST bit low
	   
	   for(i = 0;i<200;i++)  //Detection times
	   {
	   	 if(_c0cmpop != v_buf2)
	   	 {
	   	   	v_IntCnt++;  //
	   	 }
	     v_buf2 = _c0cmpop;	
	     GCC_NOP();
	     GCC_NOP();
	     GCC_NOP();
	     GCC_NOP();
	     GCC_NOP();
	     GCC_NOP();
	   } 
	   _emi = ENABLE;        
	}
	
	
	//for Testing 
	PanDetCounter++;
	/*
	char data[3] = "";
	data[0] = 0xAA;
	data[1] = v_IntCnt;
	I2C_Print(data);
	*/
	
    return v_IntCnt;
}


void  PanMoveInDetect()	//run every 100mS
{	
//	volatile u8 PanDetectPulseTH_Temp;

	//for Testing
	//bPowerState=0;
	//bErrPowerOff=0;
	//bMachineOnState=ON;
	//CookMode = 3;
	
	/*
	char data[5] = "";
	data[0] = 0xAA;
	data[1] = bPowerState;
	data[2] = bErrPowerOff;
	data[3] = bMachineOnState;
	data[4] = CookMode;
	I2C_Print(data);
	*/
	//Prepare for pot inspection
	if ((PanMoveInDet==0)&&(bPowerState==0)&&(bErrPowerOff==0))
	{
		StartPanDetect();	
	}	
	
	if ((bMachineOnState==ON)&&(CookMode!=0))	
	{
		if (PanMoveInDet>1)		
			PanMoveInDet--;
		else if ((PanMoveInDet==1)&&(bPowerState==0)&&(bErrPowerOff==0))
		{					
			PanMoveInDet=0;
				
			PanDetPulseCnt=SBR_PANDET();	//Check pot will close interrupt
							
			if (PanDetPulseCnt==0) 
			{
				PanDetPulseCnt=255;		
			}
		
			//debug=========
			//PanDetPulseCnt=5; 
			
//			PanDetectPulseTH_Temp=c_PanDetectPulseTH;							
//			if (PanDetPulseCnt> PanDetectPulseTH_Temp)
			if (PanDetPulseCnt> c_PanDetectPulseTH)
			{											
				//no pan
			
				bPanDetectedIn=0; 
				IH_Status_App.flagBit.NoPan=NO_PAN;
				Beep_Cmd=BEEP_200MS;
#ifdef UART_ASCII			  	
	  	uart_put_char('q');
	  	uart_print_uint(ControlSet_App.flagBit.beep);
	  	uart_put_char(0x0d);			
		uart_put_char(0x0A);
#endif			
				if (NoPanDetectedCnt<c_NoPanDetectedOff)
					NoPanDetectedCnt++;
				else
				{
					bErrPowerOff=1;
					NoPanDetectedCnt=0;
					ErrRecoveryTimer=c_ErrRecoveryTime;
					if (bMachineOnState==ON) 
					{			
						PowerOffProc();
						Beep_Cmd=BEEP_200MS;
					}
				}	
			}	
			else    	
			{
				// have pan
				IH_Status_App.flagBit.NoPan=HAVE_PAN;
//				bNoPAD=0;
				bPanDetectedIn=1;	
				bPanDetectedOut=0;
				NoPanDetectedCnt=0;
				if (bPowerState==0)
				{			
					if(F_LOWPOWER==0)
					{			
						IGBT_PowerOn();	
						StartWorkCount=0;
						
						//for Testing 
						char data[3] = "";
						data[0] = 0xAA;
						data[1] = PanDetPulseCnt;
						I2C_Print(data);
					}
					
					else if(F_LOWPOWER==1)
					{
						bPowerState=1;
//						Statu_LowPow_Work=1;
						StartWorkCount=0;
						
						if(0==Statu_LowPow_Work)
						{
							Statu_LowPow_Work=1;
						}
//						PowerStep=0;
						
						
						
					}
				}	
			}		
		}
	}		
}