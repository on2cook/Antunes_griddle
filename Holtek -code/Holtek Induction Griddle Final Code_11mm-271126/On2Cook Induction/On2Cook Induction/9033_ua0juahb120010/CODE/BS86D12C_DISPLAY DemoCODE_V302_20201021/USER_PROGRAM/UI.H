#ifndef  _UI_H_
#define  _UI_H_



//-----------beep
#define BEEP_200MS   1
#define BEEP_DOUBLE  2
#define BEEP_1000MS  3
#define BEEP_OFF	 0






typedef enum {

	ERROR_NO			=(u8)0,
	ERROR_RESERVED  	=(u8)1,	
	ERROR_CIRCUIT		=(u8)2,
	ERROR_IGBT_OVER_TMP	=(u8)3,
	ERROR_IGBT_NTC		=(u8)4,
	ERROR_PAN_OVER_TMP	=(u8)5,
	ERROR_PAN_NTC		=(u8)6,
	ERROR_OCP			=(u8)7,
	ERROR_OVP			=(u8)8,
	ERROR_UVP			=(u8)9,
	ERROR_I2C 			=(u8)10

} ErrorCode_TypeDef;

typedef enum{
	NO_PAN			=(bit)1,
	HAVE_PAN		=(bit)0
	
}CheckPan_TypeDef;	

void UI_Init();


#endif