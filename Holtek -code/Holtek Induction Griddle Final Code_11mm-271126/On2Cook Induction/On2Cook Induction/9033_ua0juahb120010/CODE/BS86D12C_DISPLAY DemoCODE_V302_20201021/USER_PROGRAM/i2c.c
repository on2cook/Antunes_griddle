

#include "INCLUDE.h"

bit Fg_CheckSum_Er;
bit Fg_COMMEND_RD;
bit Fg_COMMEND_WR;
bit bIIC_ERROR;


IH_Status_FLAG	 IH_Status_App;
ControlSet_Flag  ControlSet_App;

//MOTOR_FLAG  SET_MOTOR;
u8 u8_PowerStep_buf=0;	//power
volatile  u8 u8_CheckSum;	
	
volatile  u8 u8_I2cError_Cnt=0;
volatile  u8 u8_Commend=0;
volatile  u8 u8_ModeSet;	//1：Continuous heating   2：Intermittent heating

u8 PowerStep;
//u8 u8_IHStatus;
//extern IH_Status_FLAG IH_Status_App;
u8 ADLID,ADPRESSURE,ADCUR,ADVOL,ADIGBT,ADPAD; 
//extern u16 ADTOP;

//extern void IGBT_Off();
//////////////////////////////////

void I2C_Init(void) //I2C initial
{
	SCLC=1;  //inpute
	SDAC=1;

	_ifs0=0b01010000;	//SDA->PA3;SCL->PA1
	
	_iica=IIC_DeviceAddr;     //Slave address 0x72
	_iicc0= 0b00000110;  //
	_iictoc=0b10011111; 
	_iicf=0;   
	
	_iice=1;  	

}


void I2cTimeOUT()  //
{	
	if(u8_I2cError_Cnt<= IIC_TIMEOUT )	  
	{
		u8_I2cError_Cnt++;
		if(1==bIIC_ERROR)  //iic error removal
		{
			bIIC_ERROR=0;
		}
	}
	else
	{
		// Communication failure	
		bIIC_ERROR=1;  ////IIC error	
	IH_Status_App.flagBit.error=ERROR_I2C;
	}	
}

 static u8 IIC_read_data[4];
 static u8 Check_Sum = 0;	
 static u8 iic_Rx_Step=0;
 static u8	iic_Tx_Step=0;
 extern volatile unsigned char DiscretePower_Flag;
void __attribute((interrupt(0x20))) I2c_ISR(void)  //I2C Interrupt service routine
{
	
    volatile u8 IIC_temp;
			
	u8_I2cError_Cnt=0;	//20ms Will be cleared here one more time
	if(!_iictof)  // time out
	{
		if(_haas)   //_haas=1,address match trig interrupt	
		{
			
			if(_srw)  //srw=1:slave in transfer mode
			{
				{
					_htx=1;
    
                
			    	IIC_temp=(ControlSet_App.m_data)<<4;
					IIC_temp=( (~IIC_temp)&0XF0 ); //Invert the lower four bits as a check
					IIC_temp=IIC_temp+(ControlSet_App.m_data &0X0F);	
				    IIC_temp= IIC_temp^DiscretePower_Flag;
					_iicd=IIC_temp;//ControlSet				 
					Check_Sum=IIC_temp;  //                                   
					iic_Tx_Step=0;
					
					if(BEEP_OFF !=ControlSet_App.flagBit.beep )  //clr beep
					{
						ControlSet_App.flagBit.beep=BEEP_OFF;
					}
				}

			}
			else  //srw=0:slave in receive mode
			{
				_htx=0;
				_txak=0;
				_acc=_iicd;  //
//				Fg_COMMEND_RD=1;
				
			}
		}
		else	//_haas=0,data trig interrupt
		{
			if(_htx)  ///htx=1:slave in write state;
			{
				if(_rxak)  //rxak=1:master stop receiving next byte,master releases scl bus
				{
					_htx=0; _txak=0;
					_acc=_iicd;  //
					
				}	
				else //rxak=0:master wants to receive next byte;
				{
					//Receive clear
					iic_Rx_Step=0;

//					if(COMMEND_WORK_ID==u8_Commend )  //Normal communication  
					{				
						switch(iic_Tx_Step++)
						{
//							//----------------------------		
							case 0:	
                                    {
										_iicd= PowerStep;		//PowerStep
										Check_Sum=Check_Sum+PowerStep;                                    	
                                    }
									break;	
							//----------------------------
							case 1:	
									_iicd= u8_ModeSet;		//ModeSet
									Check_Sum=Check_Sum+u8_ModeSet;
									break;	
							//----------------------------							
							case 2:	
//									if(1==Fg_CheckSum_Er)//
//									{
//										Fg_CheckSum_Er=0;
//										_iicd=Check_Sum+ERROR_HEAD;  //
//									}
//									else 			//
									{
										_iicd=Check_Sum;
									}
									iic_Tx_Step=0 ;
									break;
							//----------------------------
//							//----------------------------
							default:
									iic_Tx_Step=0;
									break;
						}
					
					}
				}
			}
			else   //htx=0:slave in read state
			{
				{
					{
						switch(iic_Rx_Step)
						{
							case 0://Receive the first byte	
									iic_Rx_Step++;
									IIC_read_data[0]=_iicd;//ADIGBT
									_txak=0;		
							break;
							//----------------------------
							case 1://Receive 2nd byte    ADPAD
									iic_Rx_Step++;
									IIC_read_data[1]=_iicd;//
									_txak=0;
							break;
							//----------------------------
							case 2://Receive the 3rd byte    IH_Status_App
									iic_Rx_Step++;
									IIC_read_data[2]=_iicd;
									_txak=0;
							break;

							//----------------------------
							case 3://Receive the 4th byte  Checksum
							
								IIC_read_data[3]=_iicd;
								_txak=1;
								Check_Sum=IIC_read_data[0]+IIC_read_data[1]+IIC_read_data[2];
								if( (IIC_read_data[3]==Check_Sum) /* && (FRAME_END ==IIC_read_data[3]) */)  
								{
								//	_txak=1;    // NO ACK

									ADIGBT=IIC_read_data[0];     //
									ADPAD=IIC_read_data[1];
									
									IIC_temp=0;
									IIC_temp=(IIC_read_data[2] &0b11100000)>>5;
									IIC_temp=( (~IIC_temp)&0b00000111 ); //Invert the lower 3 bits as a check
									if( IIC_temp==(IIC_read_data[2] &0b00000111) )
									{
										IH_Status_App.m_data=IIC_read_data[2];	// byte Check_Sum OK
									}									
						
									Fg_CheckSum_Er=0;
								}
								else
								{
								//	_txak=1;    // NO ACK
									Fg_CheckSum_Er=1;
									
								}

								iic_Rx_Step=0;
							break;
							//----------------------------
							default:
							iic_Rx_Step=0;
							break;
						}
					}
				}
			}
		}	
	}	
	else  //Timeout occurred
	{
		_iictof=0;
		_iictoen=1;
	}
	_iicf=0;  //Clear the interrupt flag bit
}
