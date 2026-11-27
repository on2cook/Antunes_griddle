#include"Include.h"


bit bIIC_ERROR;			// I2c communication error bit
volatile bit DeviceACK_Flag;	//Slave answer flag
volatile bit Fg_I2c_WrRd;       //I2C read and write flag
volatile u8 u8_I2c_WrRd_1ms;
volatile u8 u8_PowerStep_buf;	//Power
volatile u8 u8_ModeSet;
volatile u8	u8_I2cError_Cnt;
IH_Status_FLAG IH_Status_App;

volatile ControlSet_Flag  ControlSet_App;


	
void IIC_Init()
{
	DeviceACK_Flag=0;
	Fg_I2c_WrRd=0;

}

//IIC Start function   
void IIC_Start()
{
	scl=0;	scl_c=0;
	DatHi();
	GCC_DELAY(I2CSP);	
	scl=1;		GCC_DELAY(I2CSP);
	DatLo();	GCC_DELAY(I2CSP);
	scl=0;		GCC_DELAY(I2CSP);
}


//IIC Stop function   
void IIC_Stop()    
{
	scl=0;
	DatLo();
	GCC_DELAY(I2CSP);
	scl=1;	GCC_DELAY(I2CSP);
	DatHi();GCC_DELAY(I2CSP);
}

void Wr_Byte(unsigned short I2CData)
{
	unsigned short temp=0b10000000;
	scl=0;
	do
	{
		if(I2CData&temp)	DatHi();
		else	DatLo();
			GCC_DELAY(I2CSP/2);
		scl=1;	GCC_DELAY(I2CSP);  // High level requires stable level
		scl=0;	GCC_DELAY(I2CSP/2);
		temp>>=1;	
	}while(temp!=0);
}

unsigned short Rd_Byte(void)
{
	unsigned short I2CData=0,temp=0b10000000;
	sda_c=1;
	do
	{
		scl=1;	GCC_DELAY(I2CSP);
		if(sda)	I2CData|=temp;
		scl=0;	GCC_DELAY(I2CSP);
		temp>>=1;
	}while(temp!=0);
	return I2CData;
}

//ACK function   
void CheckACK()
{
	unsigned char i=20;
	sda_c=1;	GCC_DELAY(I2CSP);
	scl=1;	GCC_DELAY(I2CSP);
	while(i--)
	{
		if(!sda)
		{
			DeviceACK_Flag=1;	//SDA=0,Means slave answer
			break;
		}
		GCC_DELAY(I2CSP);	
	}
	scl=0;
	GCC_DELAY(I2CSP);
}


void Communication_Task()
{

	volatile static u8 Rx_Buff[5];	//The host receives the slave data array data
	
	u8 Wr_check_sum;
	volatile u8  Check_Sum=0;
	volatile u8 i,IIC_temp;
	scl=1;
	sda=1;	
	//---------send data----------
	if(0==Fg_I2c_WrRd)
	{
		Fg_I2c_WrRd=1;	
		DeviceACK_Flag=0;
		//---Write operation---
		IIC_Start();
		Wr_Byte(DEVICE_ID|0);	//Send slave address + write operation pilot word
		CheckACK();
		{
			Wr_Byte(AD_TempIGBT);		//u8_ADIGBT
			CheckACK();
			Wr_Byte(AD_TempPad);		//u8_ADPAD
			CheckACK();
			Wr_Byte(AD_Iac);		//u8_AD_Iac
			CheckACK();
			Wr_Byte(AD_Vac);		//u8_AD_Vac
			CheckACK();
			IIC_temp=0;
			IIC_temp=IH_Status_App.m_data <<5;	//Invert the lower 3 bits as a check
			IIC_temp=( (~IIC_temp)&0b11100000 ); 
			IIC_temp=IIC_temp+(IH_Status_App.m_data &0b00011111);	
			Wr_Byte(IIC_temp);		//u8_IH_Status
			CheckACK();
			Wr_check_sum=AD_TempIGBT+AD_TempPad +AD_Iac+AD_Vac+IIC_temp;
			Wr_Byte(Wr_check_sum);	//check Code
			CheckACK();		
		}
		IIC_Stop();
		GCC_DELAY(200);		
		u8_I2c_WrRd_1ms=0;
	}
		//---------Receive data----------
	else if(u8_I2c_WrRd_1ms>=1)  ////Read and write interval: 4ms before reading
	{
		Fg_I2c_WrRd=0;
		u8_I2c_WrRd_1ms=0;
			
		{
			////-------Read data operation--------
			IIC_Start();	
			Wr_Byte(DEVICE_ID|1);	//Send slave address + read operation 
			CheckACK();	
			{
				for(i=0;i<5;i++)		//Read n data from the slave
				{
					GCC_CLRWDT();
					Rx_Buff[i]=Rd_Byte();
					sda_c=0;
					if(i>=(5-1) )	// After receiving the last data, reply NACK, if not received, reply ACK
					{
						sda=1;
					}
					else
					{
						sda=0;	
					}	
					sda_c=0;	GCC_DELAY(I2CSP);
					scl=1; 		GCC_DELAY(I2CSP);
					scl=0;		GCC_DELAY(I2CSP);
				
				}
		
				IIC_Stop();		//stop	IIC BUS
			}

		}
			
		Check_Sum=Rx_Buff[0]+Rx_Buff[1]+Rx_Buff[2];		//Check_Sum is right
		if( (Check_Sum==Rx_Buff[3]))	//
		{
			//analysis the data	 and  clear buffer
			//---------clear buffer	
			u8_PowerStep_buf=Rx_Buff[1];		
			u8_ModeSet=Rx_Buff[2];	
			IIC_temp=0;
			IIC_temp=(Rx_Buff[0] &0xf0)>>4;
			IIC_temp=( (~IIC_temp)&0X0F ); //Invert the lower four bits as a check
			if( IIC_temp==(Rx_Buff[0] &0x0f) )
			{  
				ControlSet_App.m_data=Rx_Buff[0];
			}
			
			u8_I2cError_Cnt=0;	     	// 						
		}
		else
		{
			GCC_NOP();
		}
		
	}
}


void I2cTimeOUT()  //
{	
	if(u8_I2cError_Cnt<= IIC_TIMEOUT	 )	  
	{
		u8_I2cError_Cnt++;
		if(1==bIIC_ERROR)  //iic error removal
		{
			bIIC_ERROR=0;
			bErrPowerOff=0;
			
		}
	}
	else
	{
		// Communication failure	
		bIIC_ERROR=1;  
		IH_Status_App.flagBit.error=ERROR_I2C;
		bErrPowerOff=1;		
		IGBT_Off();  
	}	
}


