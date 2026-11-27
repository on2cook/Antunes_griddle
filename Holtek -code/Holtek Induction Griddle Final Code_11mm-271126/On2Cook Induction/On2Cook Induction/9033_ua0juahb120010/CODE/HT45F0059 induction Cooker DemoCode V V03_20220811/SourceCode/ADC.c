#include "Include.h"

u8 ucRamTest3=0x55;

volatile u8 ADVOL,ADIGBT,ADPAD; 
volatile u16 ADCUR ;
volatile u8 AD_Vac,AD_Iac,AD_TempPad,AD_TempIGBT,AD_DataReady;
bit Fg_AD_Convert_Ok;
volatile u8 Adrl_Buf=0,Adrh_Buf=0,Ad_ChannelIndex=0;

void ADC_Init(void)
{
	
	_sadc1 = 0b00001100;
	_sadc0 = 0b00100010;		
	
	AD_DataReady=0;	
	bAD_StartCapture=1; 
}



void AD_Convert()   //Put interrupt
{
	switch(Ad_ChannelIndex)	//
	{

		//--------------
		case 0:
			//_sadc0=4|0x20;     //ADCUR	AN4
			_sacs3 = 0;
			_sacs2 = 1;
			_sacs1 = 0;
			_sacs0 = 0;
		break;	
		//--------------
		case 1:
		
		break;
		//--------------
		case 2:
		break;
		//--------------
		case 3:
		break;
		//--------------
		case 4:
		break;
		//--------------
		case 5:
		break;
//		//--------------
		case 6:
			//_sadc0 = 1|0x20;	//ADVOL		AN1
			_sacs3 = 0;
			_sacs2 = 0;
			_sacs1 = 0;
			_sacs0 = 1;
		break;	
		//--------------		
		case 7:
			//_sadc0=3|0x20;     //ADPAD	AN3
			
			_sacs3 = 0;
			_sacs2 = 0;
			_sacs1 = 1;
			_sacs0 = 1;
			
//			_sacs3 = 0;  //DEBUG
//			_sacs2 = 1;
//			_sacs1 = 0;
//			_sacs0 = 1;			
			
		break;	
		//--------------
		case 8:		
			//_sadc0=5|0x20;     //ADIGBT	AN5
			_sacs3 = 0;
			_sacs2 = 1;
			_sacs1 = 0;
			_sacs0 = 1;
		break;	
		//--------------		
		default:
		break;		
	}
	_start=0;
//	GCC_NOP();
	_start=1;
//	GCC_NOP();
	_start=0;
	while(_adbz);   //poll the ADCR regsiter EOCB bit to detect end of A/D conversion	
//    Adrl_Buf = _sadol;
    Adrh_Buf = _sadoh;   
    Fg_AD_Convert_Ok=1;   // A piece of data OK
}   


void  ADC_Task()
{

	
	static u16 v_buf_acc=0;
	static u8 v_buf_min=0,v_buf_max,v_buf=0;
	static u8 AD_cnt=0; 

    if (bAD_StartCapture==1) 
    {
	    AD_DataReady = 0;
		if(1==Fg_AD_Convert_Ok) //  A piece of data OK
		{
			Fg_AD_Convert_Ok=0;	
				
//			v_buf=(Adrh_Buf<<4)+(Adrl_Buf>>4);	
			v_buf=Adrh_Buf;
			if(!AD_cnt)	////The first data is stored in the maximum and minimum registers, and the maximum and minimum values are filtered from the second
			{
				v_buf_min=v_buf;
				v_buf_max=v_buf;
				v_buf_acc=0;
			}
			else
			{
				if(v_buf_min>v_buf)	//Filter maximum and minimum
				{
					v_buf_min=v_buf;
				}
				if(v_buf_max<v_buf)
				{
					v_buf_max=v_buf;
				}
			}
			v_buf_acc=v_buf_acc+v_buf;
			
			AD_cnt++;
			if(AD_cnt>=10)
			{
				AD_cnt=0;
				v_buf_acc=(v_buf_acc-v_buf_max-v_buf_min)>>3;
							    
			    switch(Ad_ChannelIndex)
			    {
					case 0:	
					 //   ADCUR=v_buf_acc>>4;		//8bit
					    ADCUR=v_buf_acc;		//8bit
					    
						break;
						//----------------------------	
					case 1:	
					    ADCUR=ADCUR+v_buf_acc;		//8bit
						break;
						//----------------------------
					case 2:	
					    ADCUR=ADCUR+v_buf_acc;		//8bit					    
					    
						break;
						//----------------------------			
					case 3:	
					    ADCUR=ADCUR+v_buf_acc;		//8bit					    
					    
						break;
						//----------------------------	
					case 4:	
					    ADCUR=ADCUR+v_buf_acc;		//8bit					    
					    
						break;
						//----------------------------	
					case 5:	
					    ADCUR=ADCUR+v_buf_acc;		//8bit					    
					    ADCUR=ADCUR/6;
						break;
						//----------------------------	

					case 6:	
					    ADVOL=v_buf_acc;		//8bit
						break;
						//----------------------------
					case 7:
				      	ADPAD=v_buf_acc;  	//8BIT 
						break;
						//----------------------------

					case 8:
						ADIGBT=v_buf_acc;   	//8bit					
						break;
						//----------------------------
	
					default:
						break;
			    }
				Ad_ChannelIndex++;
			    if(Ad_ChannelIndex >= 9)  //Number of channels
			    {
			       Ad_ChannelIndex=0;
			       AD_DataReady = 1;
			       bAD_StartCapture=0;	
			    } 	
			}	
		}    	
    }		
	
	if (AD_DataReady==1) //Copy ready ADC data   
	{
		bAD_StartCapture=1;
		AD_Vac = ADVOL;
		AD_Iac = ADCUR;
		AD_TempPad = ADPAD;
		AD_TempIGBT = 255 - ADIGBT;
		
		
		

	}	
} 