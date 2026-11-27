#ifndef  _I2C_H_
#define  _I2C_H_


//IIC
#define		SDA		_pa3		
#define		SDAC	_pac3	

#define		SCL		_pa1
#define		SCLC	_pac1
//////////////////////////////////

#define		IIC_DeviceAddr	0X72	
#define		ERROR_HEAD  3	//	_pa3

#define		IIC_TIMEOUT 25

#define	FRAME_END	0X7B	
#define	DEVICE_ID	0X72	
#define	COMMEND_INIT_ID		0X01	//
#define	COMMEND_WORK_ID		0X11	//


typedef union
{
	struct
	{ 
	  u8    heat_select		:1	     ;//
	  u8	set_motor_address		:2;//
	  u8	ppgta_plus		:1;	//
	  u8    ppgta_minus 	:1;
	  u8	nc:	3;
	}flagBit;    
	u8 m_data;    
}
MOTOR_FLAG; 

typedef union
{
	struct
	{      
	  u8	error  	:4;
	  u8	NoPan  	:1;
 	  u8	inverse	:3;
	  
	}flagBit;    
	u8 m_data;    
}IH_Status_FLAG; 

typedef union
{
	struct
	{      
	  u8	fan		:1;	
	  u8	beep	:2;		
	  u8	on_off	:1;
	  u8	inverse	:4;
	}flagBit;    
	u8 m_data;    
}
ControlSet_Flag;


#define	 NO_ERROR		0	
#define	 CIRCUIT_ERROR  2	
#define	 IGBT_NTC_ERROR 4
#define	 BOT_NTC_ERROR  6	
extern IH_Status_FLAG un_IHapp;


void Cook_Flow();


void I2C_Init(void); 
void I2cTimeOUT();  //
extern u8 PowerStep;


extern IH_Status_FLAG IH_Status_App;
extern ControlSet_Flag  ControlSet_App;
extern volatile u8 u8_ModeSet;
#endif