

#ifndef _IIC_H_
#define _IIC_H_
//HT45F0057
//#define sda_c	_pbc0
//#define sda		_pb0
//
//#define scl_c   _pbc4
//#define scl   	_pb4

#define sda_c	_pac0
#define sda		_pa0

#define scl_c   _pac2
#define scl   	_pa2
#define DatHi()		sda_c=1/*,sda_pu=1 */ 
#define DatLo()		sda_c=0,sda=0

//#define I2CSP		160    //8MHz
#define I2CSP		320    //16MHz
#define	I2CFAIL_CNT			10	
#define	FRAME_END			0X7B	
#define	DEVICE_ID			0X72	//Slave Address  
#define	COMMEND_INIT_ID		0X01	//Command word
#define	COMMEND_WORK_ID		0X11	//Command word


#define IIC_TIMEOUT			100	//20ms *100=2s

//typedef struct {
//	unsigned char b0 : 1;
//	unsigned char b1 : 1;
//	unsigned char b2 : 1;
//	unsigned char b3 : 1;
//	unsigned char b4 : 1;
//	unsigned char b5 : 1;
//	unsigned char b6 : 1;
//	unsigned char b7 : 1;
//} _bits;
//
//
//typedef union
//{
//	struct
//	{      
//	  u8	error  	:4;
//	  u8	NoPan  	:1;
// 	  u8	inverse	:3;
//	}flagBit;    
//	u8 m_data;    
//}IH_Status_FLAG; 
//
//
//typedef union
//{
//	struct
//	{      
//	  u8	fan		:1;	
//	  u8	beep	:2;		
//	  u8	on_off	:1;
//	  u8	inverse	:4;
//	}flagBit;    
//	u8 m_data;    
//}
//ControlSet_Flag;


// ErrorCode rang 0~15
typedef enum {

	ERROR_NO			= (u8)0,	
	ERROR_IGBT_OVER_OVP = (u8)1,
	ERROR_CIRCUIT		= (u8)2,
	ERROR_IGBT_OVER_TMP	= (u8)3,
	ERROR_IGBT_NTC		= (u8)4,
	ERROR_PAN_OVER_TMP	= (u8)5,
	ERROR_PAN_NTC		= (u8)6,
	ERROR_OCP			= (u8)7,
	ERROR_OVP			= (u8)8,
	ERROR_UVP			= (u8)9,
	ERROR_I2C 			= (u8)10,	
	
} ErrorCode_TypeDef;

typedef enum{
	NO_PAN			= (bit)1,
	HAVE_PAN		= (bit)0
	
}CheckPan_TypeDef;	
	


extern volatile u8 u8_I2c_WrRd_1ms;
extern volatile u8 u8_PowerStep_buf;	//Power
extern volatile u8 u8_ModeSet;
extern IH_Status_FLAG IH_Status_App;
extern volatile ControlSet_Flag  ControlSet_App;




void IIC_Init();
void Communication_Task();
void I2cTimeOUT();  //


#endif