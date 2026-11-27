#include"Include.h"

//volatile u16  Debug_Num;

void main()
{
	_ppgatcde=1;
	GCC_DELAY(50000);
    ClearMemory();	
    System_Init();
 
    GCC_DELAY(1000);

    _emi = ENABLE;	
    
    Beep_Cmd=3;	
    
    
    // For PPG Testing 
    
    /*
	while(1)
	{
		
	    _emi = DISABLE;
		   
	   _ppgta8 = 1;	   
	   
	   _ppgta = c_PAN_DETECT_PPGTA;
	
	   //_ppgc0 = 0b10100010;	//0xa2; //Start PPG, enable comparator 2 and 3 to stop PPG _ppgc0
	   _ppgc0 = 0b10000010;
	   	while(_pst == 1); //Wait PST bit low
	    //while(1);
	    
	    PanMoveInDetect();    //Check pot
	    GCC_DELAY(1000);
	}
	*/
	
    ///////////////////
	while(1)
	{ 	
		//------TEST
		GCC_CLRWDT();	
				
				
		Ram_Test(); //Test RAM data, RAM is error, start watchdog		
		
//-----------------Multi-Tasks---------------------//
	//	ADC_Task();	   //Give AD amplitude to global variable		    
		ProtectWithAD_Task();//Some protection mechanism processing related to AD	    
	    Surge_Protect();  //Inrush current protection	
	    
		
		if (T1S_event==1)
		{
		   T1S_event = 0;
		   
		   // DEBUG
		//   Debug_Code();
	
		   OverCurrentHW_Cnt();    //Hardware overcurrent count
		   OverTEMP_PowerDrop();   //IGBT Over temperature reduces power
		   Ntc_Detect();           //NTC error detection
		   ProtRecoverySlow();      //Error recovery
		  
		}

		//----- 100mS routine task ------
		if (T100mS_event==1)
		{
			T100mS_event=0;	
			
			Communication_Task();			

			PanMoveInDetect();    //Check pot
			PowerControl_Task(); 
	
		}
		//----- 20mS routine task ------
		if (T20mS_event==1)
		{
			T20mS_event=0;	
			UI_Task(); //every 20mS	
			

				PanMoveOutDetect(); //run every 20mS

			I2cTimeOUT();//I2C error test			
				
		}
		//----- 1mS routine task ------
	    if(1==T1mS_event)
		{
			T1mS_event=0;
			TimeBase() ;  //Subroutine execution time count		   
			
  	
		}		
	}
}



void Debug_Code()
{
#ifdef UART_ASCII

//	uart_print_uint(PowerStep);
//	uart_put_char(',');
//	uart_print_uint(u16ErrorBuf);
//	uart_put_char(',');
//	uart_print_uint(AD_Vac);
//	uart_put_char(',');
//	uart_print_uint(AD_Iac);
//	uart_put_char(',');
//	uart_print_uint(PPGTA_copy);
//	uart_put_char(',');
//	uart_print_uint(u8_PowerStep_buf);
//	uart_put_char(',');
//	uart_print_uint(PowerIV);
//	uart_put_char(',');
//	uart_print_uint(AD_TempIGBT);
//	uart_put_char(',');
//	uart_put_char(0x0d);			
//	uart_put_char(0x0A);
	
#endif
}

void I2C_Print(char *data)
{
//	IIC_Start();
//	Wr_Byte(DEVICE_ID|0);	//Send slave address + write operation pilot word
//	CheckACK();
//	int x;
//	for(x=0;data[x]!=0;x++)
//	{
//		Wr_Byte(data[x]);		//u8_ADIGBT	
//		CheckACK();
//	}
//	IIC_Stop();	
}



