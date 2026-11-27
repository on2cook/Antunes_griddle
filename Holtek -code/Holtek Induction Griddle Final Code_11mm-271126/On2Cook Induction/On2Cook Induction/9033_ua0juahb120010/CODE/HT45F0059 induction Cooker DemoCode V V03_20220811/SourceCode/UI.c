#include"Include.h"

u8 ucRamTest1=0x55;  //put it in different area
volatile u8 CookMode;

void  UI_Task() 
{
      if(ControlSet_App.flagBit.on_off==0)
      {
      	    bMachineOnState=OFF; //power down
      }
 //     else if( (u8_PowerStep_buf >=POWER_STEP_MIN) && (u8_PowerStep_buf <=POWER_STEP_MAX) )	// MACHINE ON
  	  else if(u8_PowerStep_buf>1)
      {
			if(OFF==bMachineOnState)  //Power on
			{
				bMachineOnState=ON;
				PowerOnProc(); 	
				// Clear error flag
				bErrPowerOff=0;				
			}
			CookMode=3;	//
			if(0!=CookMode)
			{
				if(PowerStep!=u8_PowerStep_buf)
	      		{
	      			if(u8_PowerStep_buf<50)
	      			{
	      			  PowerStep = u8_PowerStep_buf;
	      			  
      			  		F_LOWPOWER=1;

						if(0==Statu_LowPow_Work)
						{
							Statu_LowPow_Work=1;
						}
	      			
	      				
//	      				if(1==bPowerState)
//	      				{
//		      			  	F_LOWPOWER=1;
//		      			  	uart_put_char('F');
//							if(0==Statu_LowPow_Work)
//							{
//								Statu_LowPow_Work=1;
//							}
//	      				}
//	      				else
//	      				{
//	      					F_LOWPOWER=0;
//	      					Statu_LowPow_Work=0;
//	      					uart_put_char('H');
//	      				}
	      				
				
		//------------------------低功率控制--------------------

						if(PowerStep==6)		//120W
						{
							ovp_end_cnt=2;//			
							//	lowPowStopCnt=4;				
						}
						else if(PowerStep==15)	//300W
						{	
							ovp_end_cnt=3;//	
							//	lowPowStopCnt=5;	
						}
						else if(PowerStep==30)	//600W
						{	
							ovp_end_cnt=4;//	
							//	lowPowStopCnt=5;
						}
						else if(PowerStep==45)	//900W
						{	
							ovp_end_cnt=5;//	
						//	lowPowStopCnt=6;
						}
						lowPowStopCnt=6;		//one power cycle using 6 AC cycle =60 ms；
						
	      			}
	      			else
	      			{
					  	PowerStep=u8_PowerStep_buf;
//					  	if(1==F_LOWPOWER)
//					  	{
//
//							Statu_LowPow_Work=0;
//							
//							//DISABLE PPG2,  PPG INIT  OVP 
//
//					  	}
					  	Statu_LowPow_Work=0;
					  	F_LOWPOWER=0;
					  	
					  //1600W Frequency shaking Enter hardware frequency shaking mode flag
					  if(PowerStep >=80)  
					  {  
					 	 HW_State_type1.bits.HW_Approach=1;      
					  }
					  else
					  {
					  	 // 
					  	 if(HW_State_type1.bits.HW_Approach)   
					  	 {
					 	 	 HW_State_type1.bits.HW_Approach=0;

					 	 	 // Change the initial value of PPG width to prevent power surge
					 	 	 HW_State_type1.bits.HW_Approach_Disable=1;
					  	 }
					  }
	      			}
					bPowerStepChanged=1;
	      		}
			}
      }
      
      if(OFF==bMachineOnState)
      {
		PowerOffProc();	
		bErrPowerOff=0;	
			F_LOWPOWER=0;
			Statu_LowPow_Work=0;
      }
      
      //------- beep
      
      
      if(0!=ControlSet_App.flagBit.beep)
      {  		 

#ifdef UART_ASCII
 	  	uart_put_char('e');
	  	uart_print_uint(ControlSet_App.flagBit.beep);
	  	uart_put_char(0x0d);			
		uart_put_char(0x0A);  
#endif	  
      
      	 Beep_Cmd=ControlSet_App.flagBit.beep;    
      	   	 
      	 ControlSet_App.flagBit.beep=0;	
		       	 
      }
      Beep_Task() ; 
    
}

