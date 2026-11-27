#include"Include.h"




void __attribute (( interrupt(0x04) ))  ISR_OVP(void) // 
{
	
	_ovpf = 0;	

	OVP_adj_flag = 1;
	if(bStartPPG==1)
	{
		bStartPPG = 0;
       _pst=1;    //
		_prsen=1;  //	
	
//  	_t2on = 0;  
   	_t2on = 1;
   	}
  	if(F_LOWPOWER==1 && (1==bPowerState) )
  	{	
  		ovp_cnt++;
  		lowPowTimeCnt=0;  	  	
  	}  		
  	else
  	{
  		// disable  PPG
  		ovp_cnt=0;
  		Statu_LowPow_Work=0;
  		lowPowTimeCnt=0;
  	}
  	
	if(1==Statu_LowPow_Work )
	{			
		lowPowFunInit();
		
	}
	
	/*
	char data[10] = "";
	data[0] = 0xAA;
	data[1] = ovp_cnt;
	I2C_Print(data);	
	*/
	
}



//500us interrupt
void __attribute( ( interrupt(0x10) ) ) ISR_tmr0 (void)  
{

	volatile static u8 Timer1mS=0;

	Timer1mS++;
	if(Timer1mS>=2)			//1ms
	{
		Timer1mS =0;
		T1mS_event=1;
		AD_Convert() ;  		
		u8_I2c_WrRd_1ms++;	
			
		ADC_Task();	   	
	}	
	
	_t0f = 0;			
}


//150us interrupt 
void __attribute( ( interrupt(0x28) ) ) ISR_tmr2 (void)
{
	volatile static u8 Timer10mS=0 ;
		
	lowPowControl();		//ppg2 ON

	
	if(OVP_adj_flag == 0)
	{	
			AdjPower(); 		
		Timer10mS = 0;
	}
    else if(OVP_adj_flag == 1)
	{
		Timer10mS++;    
 //		if(Timer10mS==48)  //48*150us=7.2ms
 	if(Timer10mS==12)  
		{
		    OVP_adj_flag = 0;
		    Timer10mS = 0;

		    bPowerAdjStart=1;
	    }		
	}
	_t2f = 0;	
}

void __attribute (( interrupt(0x08) ))  ISR_CMP1(void)
{
	_cp1f=0;
	
	PPGTA_copy=PPGTA_copy+6;
	
	if (PPGTA_copy>c_MaxPPGT)  
	{	
		PPGTA_copy=c_MaxPPGT; // ppg pulse width limite
	}
	else if (PPGTA_copy<c_MinPPGT)	
	{
		PPGTA_copy=c_MinPPGT;
	}	
	while(_pst == 1);	//Wait PST bit low
	if(PPGTA_copy>255)
	{
		_ppgta8=1;
	}
	else
	{
		_ppgta8=0;	
	}
	_ppgta=PPGTA_copy& 0XFF;
	
	u16ErrorBuf |=0b0010000000000000;	

}

////----------Surge  -----------------------
void __attribute (( interrupt(0x18) ))  ISR_CMP2(void)
{
	//--------------Surge-----------------------
	bSurgeHW=1;	
	ErrRecoveryTimer=c_ErrRecoveryTime;	
	_cp2f=0;
}


void __attribute (( interrupt(0x1c) ))  ISR_CMP3(void)
{
	//--------------OverCurrent-----------------------
	if(1==bOverCurrentHW_RE)							//The second time and 1-3S overcurrent again within 2s
	{
		bOverCurrentHW_RE=0;
		if(ucOverI_S_Cnt>0 && ucOverI_S_Cnt<=3)			//1-3S Overcurrent again within 2s
		{
			bErrOverCurrent=1;	 //Overcurrent
			ErrRecoveryTimer=c_ErrRecoveryTime;			//
		}
	}
	else											
	{
		bOverCurrentHW=1;		   //Close 1s
		bOverCurrentHW_RE=1;       //Record the overcurrent  
		ErrRecoveryTimer=c_ErrRecoveryTime-2;  //Recovery after 1S			
		ucOverI_S_Cnt=0;   		   //Clear count
	}
	_cp3f=0;	
}

void __attribute((interrupt(0x34))) ISR_ppgatcd(void)
{
	_ppgatcdf=0;
	_ppgatcde=0;		
}


void __attribute((interrupt(0x38))) ISR_ppgretri(void)
{

	_ppgrnf=0;


	_ppg2m1=0;			//PPG2M0~1:10  ppg2 Width =ppg =18V
	_ppg2m0=0;			//1	


	_c0en=1;	//
	_pst=1;
	Statu_LowPow_Work=2; //ppg2 WORKING	flag
		LowPowerADJ_flag=1;
	
}
