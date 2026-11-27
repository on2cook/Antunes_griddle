#include "Include.h"



volatile u8 OverVoltageCnt,UnderVoltageCnt,OverCurrentCnt; 
volatile u8 ErrRecoveryTimer;
volatile u8 IGBTOverVoltageCnt;
volatile u8 OverPADtemper_Cnt,OverPADtemper_Cnt1;
volatile u8  ucOverI_S_Cnt;  // Over current count
volatile u8  ucNtc_HotTIME;  //NTC warm-up counter
volatile u16 uiOvertemperCnt68;   //IGBT over temperature exceeds 68???? counter
volatile u16 u16ErrorBuf = 0;

volatile HW_State_type  HW_State_type1;

void  ProtectWithAD_Task()
{
	static u8 OverIGBTtemper_Cnt=0;	
	if(AD_DataReady == 1)	//A set of AD data collection completed
	{
		//---- Over Voltage Detect ----
		if (AD_Vac>=c_MaxVol)  
		{
			if (OverVoltageCnt < c_OverVoltageCnt_TH)
				OverVoltageCnt++;		//count the time of OverVoltage 	
			else
			{
				bErrOverVoltage=1;			
				ErrRecoveryTimer=c_ErrRecoveryTime;
			}	
		}
		else if (OverVoltageCnt>0) 
		{
			OverVoltageCnt--;
		}
		
		if(1==bErrOverVoltage)
		{
			IGBT_Off();
			bErrPowerOff=1;
			u16ErrorBuf |=0b0000000000000001;
			
			IH_Status_App.flagBit.error=ERROR_OVP;	
		}
		
		//---- Low Voltage Detect ----
		if (AD_Vac<c_MinVol)
		{
			if (UnderVoltageCnt < c_UnderVoltageCnt_TH)
				UnderVoltageCnt++;		//count the time of UnderVoltage 
			else
			{	
				bErrUnderVoltage=1;	
				ErrRecoveryTimer=c_ErrRecoveryTime;		  				
			}	
		}	
		else if (UnderVoltageCnt>0) 
		{
			UnderVoltageCnt--;
		}
		
		if(1==bErrUnderVoltage)
		{
			IGBT_Off();
			bErrPowerOff=1;
			u16ErrorBuf |=0b0000000000000010;
			IH_Status_App.flagBit.error=ERROR_UVP;
		}
		//---- Over Current Detect ----
		if (AD_Iac>=c_AD_MaxCurrent)
		{
			if (OverCurrentCnt < c_OverCurrentCnt_TH)
				OverCurrentCnt++;		//count the time of OverCurrentCnt 
			else		
			{
				bErrOverCurrent=1;
				ErrRecoveryTimer=c_ErrRecoveryTime;
				u16ErrorBuf |=0b0000000000000100;
			}	
		}	
		else if (OverCurrentCnt>0) 
		{
			OverCurrentCnt--;
		}
		
		//---- Error Processing ----
//			if ( (1==bIgbtNtcError) || (1==bPadNtcError) || (1==bErrOverCurrent) )
//			{
//				bErrPowerOff=1;	
//	
//				if(1==bErrOverCurrent)  
//				{
//					IH_Status_App.flagBit.error=ERROR_OCP;
//					u16ErrorBuf |=0b0000000000001000;
//				}
//							
//				if(1==bIgbtNtcError)
//				{
//					if(AD_TempIGBT>=c_NTC_OPENCIRCUIT)   //NTC open circuit
//					{
//						IH_Status_App.flagBit.error=ERROR_IGBT_NTC;		//igbt NTC malfunction	
//						
//					}
//					if(AD_TempIGBT<=c_NTC_SHORTCIRCUIT)  //NTC Short circuit
//					{	
//						IH_Status_App.flagBit.error=ERROR_IGBT_NTC;   //igbt NTC malfunction	
//					}
//					u16ErrorBuf |=0b0000000000010000;
//					
//				}
//				if(1==bPadNtcError)
//				{
//					if(AD_TempPad>=c_NTC_OPENCIRCUIT)  //NTC Short circuit
//					{
//						IH_Status_App.flagBit.error=ERROR_PAN_NTC;   			//error code
//					}
//					if(AD_TempPad<=c_NTC_SHORTCIRCUIT)   //NTC open circuit
//					{
//						IH_Status_App.flagBit.error=ERROR_PAN_NTC;   			//error code
//					}
//					u16ErrorBuf |=0b0000000000100000;
//				}
//				if (bMachineOnState==ON)    //Switch machine flag
//				{			
//					PowerOffProc(); 
//				}	
//			}
//			


//			//---- Over temperature Detect ----
//			if (bMachineOnState==ON)    //Stove surface overheated
//					
//				{
//					if ((AD_TempPad>=c_T_PAD_OTEMP1)&&(AD_TempPad<c_NTC_OPENCIRCUIT))  //Over temperature and not short circuit
//					{
//						if (OverPADtemper_Cnt1 <c_OvertemperCnt)
//						{	OverPADtemper_Cnt1++;		//count the time of Overtemp 
//								
//						}
//						else
//						{
//							bErrPAD_Otemper=1;	
//							bErrPAD_Otemper_ForOn=1;
//							u16ErrorBuf |=0b0000000010000000;
//						}	
//					}	
//					else if (OverPADtemper_Cnt1>0) 
//					{
//						OverPADtemper_Cnt1--;
//					}
//				}
//				if(1==bErrPAD_Otemper)
//				{
//					IGBT_Off();
//					bErrPowerOff=1;
//	                u16ErrorBuf |=0b0000000100000000;
//					IH_Status_App.flagBit.error=ERROR_PAN_OVER_TMP;
//					if (AD_TempPad <c_T_PAD_RECOVER)    
//					{
//						bErrPAD_Otemper=0;
//						bErrPowerOff=0;
//						OverPADtemper_Cnt=0;
//						OverPADtemper_Cnt1 = 0;
//						IH_Status_App.flagBit.error=ERROR_NO;
//						
//					}
//				}	
//				
//			else
//			{
//				bErrPAD_Otemper=0;
//				OverPADtemper_Cnt=0;
//				OverPADtemper_Cnt1 = 0;
//			}	
//			
//	//		if (bMachineOnState==ON)    //IGBT over temperature
//	//		{
//				if ( AD_TempIGBT<=c_T_IGBT_OTEMP&&(AD_TempIGBT>c_NTC_SHORTCIRCUIT))    //Over temperature and not short circuit
//				{
//					if (OverIGBTtemper_Cnt < c_OvertemperCnt)
//						OverIGBTtemper_Cnt++;		//count the time of OverVoltage 	
//					else
//					{
//						bErrIGBT_Otemper=1;		
//						bErrIGBT_Otemper_ForOn=1;	
//						u16ErrorBuf |=0b0000001000000000;	
//					}	
//				}	
//				else if (OverIGBTtemper_Cnt>0) 
//				{
//					OverIGBTtemper_Cnt--;
//				}		
//				if(1==bErrIGBT_Otemper)
//				{
//					IGBT_Off();
//					bErrPowerOff=1;
//					IH_Status_App.flagBit.error=ERROR_IGBT_OVER_TMP;
//					if (AD_TempIGBT >c_T_IGBT_RECOVER)    
//					{
//						bErrIGBT_Otemper=0;
//						bErrPowerOff=0;
//						OverIGBTtemper_Cnt=0;
//						IH_Status_App.flagBit.error=ERROR_NO;
//	
//					}
//				}	
//	//		}	
//	//		else
//	//		{
//	//			bErrIGBT_Otemper=0;
//	//			OverIGBTtemper_Cnt=0;
//	//		}			
//		
//		}			
}

void  ProtRecoverySlow()  //Error recovery
{
	if (ErrRecoveryTimer>0) 
	{
		ErrRecoveryTimer--;	
		if (ErrRecoveryTimer==0) 
		{
			if(1==bErrOverCurrent)  //Overcurrent
			{
				bErrOverCurrent=0;
				IH_Status_App.flagBit.error=ERROR_NO;
			}	
	//----------------Flag bit that will be restored after normal work----------						
			if((1==bErrOverVoltage)||(1==bErrUnderVoltage))
			{		
				bErrOverVoltage=0;
				bErrUnderVoltage=0;		
				bErrPowerOff=0;	   //Clear the shutdown flag and restore the original state
				IH_Status_App.flagBit.error=ERROR_NO;
			}
			if(1==bSurgeHW||1==bOverCurrentHW)  //Surge or the first hardware overcurrent within 3s
			{
				bSurgeHW=0;
				bOverCurrentHW=0;
				bErrPowerOff=0;	 //Clear the shutdown flag and restore the original state	
			}
	//-------------Other flags--------------------------
			if((1==bOverVoltageHW))	//IGBT VCE
			{
				bOverVoltageHW=0;	
				_rlbf=0;
			}			

		}	
	}	
}


void Surge_Protect()  
{
	if(1==bSurgeHW)
	{
		IGBT_Off();
		bErrPowerOff=1;
		#ifdef UART_ASCII
		uart_put_char('*');	
		uart_put_char(0x0d);			
	    uart_put_char(0x0A);
		#endif	
        u16ErrorBuf |=0b0000010000000000;	
        
	}
	

		
	if(1==bOverCurrentHW)
	{
		IGBT_Off();
		bErrPowerOff=1;
	    u16ErrorBuf |=0b0001000000000000;
	}	
}


void ISR_CP2CP3_INIT()
{
	_cp1e=1; //Comparator 1 interrupt enable
	_cp1f=0; //Comparator 1 interrupt request bit is cleared
	_cp2e=1; //Comparator 2 interrupt enable
	_cp2f=0; //Comparator 2 interrupt request bit is cleared
	_cp3e=1; //Comparator 3 interrupt enable
	_cp3f=0; //Comparator 3 interrupt request bit is cleared
	_rlbf=0; //PPG Reload from PPGTA
	
	_ovpf = 0; //OVP interrupt request flag 
	_ovpe = 1; //OVP interrupt Enable
}

void OverCurrentHW_Cnt()
{
   if(1==bOverCurrentHW_RE)	
   {
   	 if(ucOverI_S_Cnt<20)  
   	    ucOverI_S_Cnt++;
   }
}


static volatile u8 ucNtc_IgbtError_CNT __attribute__((at(0x189)));
static volatile u8 ucNtc_PadError_CNT __attribute__((at(0x18A)));

//	void Ntc_Detect()	// ----NTC open circuit or short circuit Detect-----
//	{				
//			if ( ( (bMachineOnState==ON)&&(CookMode!=0) )||(u8_ModeSet==2))   //u8_ModeSet==2 Intermittent heating
//			{
//				if(ucNtc_HotTIME<(60*2) ) //Warm up 2min
//				{
//					ucNtc_HotTIME++;
//				}
//				else
//				{
//				//	----------------------IGBT NTC trouble
//					if( (AD_TempIGBT>=c_NTC_OPENCIRCUIT)||(AD_TempIGBT<=c_NTC_SHORTCIRCUIT) )	//IGBT NTC Open circuit or short circuit
//					{
//						if(ucNtc_IgbtError_CNT<c_NTC_TIMEOUT)  
//						{
//							ucNtc_IgbtError_CNT++;
//						}
//						else
//						{
//							bIgbtNtcError=1;     //IGBT NTC Open circuit or short circuit
//						}
//					}	
//					else
//					{
//						ucNtc_IgbtError_CNT=0;	
//					}
//				//-------------------------PAD NTC trouble						
//					if( (AD_TempPad >= c_NTC_OPENCIRCUIT)||(AD_TempPad <= c_NTC_SHORTCIRCUIT ) ) 
//					{
//						if(ucNtc_PadError_CNT<c_NTC_TIMEOUT)
//						{
//							ucNtc_PadError_CNT++;
//						}
//						else
//						{
//							bPadNtcError=1;	     //PAD NTC Open circuit or short circuit
//						}
//					}
//					else
//					{
//						ucNtc_PadError_CNT=0;
//					}					
//				}			
//			}
//			else
//			{
//				ucNtc_HotTIME=0;
//				bIgbtNtcError=0;
//				bPadNtcError=0;
//				ucNtc_IgbtError_CNT=0;
//				ucNtc_PadError_CNT=0;
//			}
//	}
		//---- Over temperature Detect ----
void OverTEMP_PowerDrop()
{		
//-------------------------------	
	if (bMachineOnState==ON)
	{
		if (AD_TempIGBT<=c_T_IGBT_POWERDROP)
		{
		    if(uiOvertemperCnt68< c_5Min)
		    {
		    	uiOvertemperCnt68++;
		    }
		    else
		    {
		    	bProtect68=1;    
		    }	
		}		
		else if (uiOvertemperCnt68>0)   	
		{
			uiOvertemperCnt68--;
		}
	}		
	else   
	{
		uiOvertemperCnt68=0;	
	}
	if(1==bProtect68)
	{
		if (AD_TempIGBT>c_T_IGBT_POWERDROP1)	 
		{
			bProtect68=0;
			uiOvertemperCnt68=0;
			bPowerStepChanged=1;     //Power change flag
		}
	}
}

















