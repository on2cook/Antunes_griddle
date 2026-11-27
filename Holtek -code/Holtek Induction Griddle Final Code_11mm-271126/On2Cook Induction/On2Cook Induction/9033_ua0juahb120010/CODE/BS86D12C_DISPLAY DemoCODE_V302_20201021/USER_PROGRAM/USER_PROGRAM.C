
               
//#include    "USER_PROGRAM.H"  
#include    "INCLUDE.h"               
//==============================================
//**********************************************
//==============================================
DEFINE_ISR (Interrupt_Extemal, 0x04)

{
	
GCC_NOP();	
	
}
#define	c_T_PAD280	246	
#define	c_T_PAD260	236
#define c_T_PAD240	208
#define c_T_PAD235	195
#define	c_T_PAD175	188	
#define	c_T_PAD170	184	
#define	c_T_PAD167	181	//Others function temperature
#define	c_T_PAD160	149
#define	c_T_PAD155	119
#define	c_T_PAD150	116
#define	c_T_PAD148	108
#define	c_T_PAD130  101
#define	c_T_PAD110  92
#define	c_T_PAD108	88
#define	c_T_PAD105  82
#define	c_T_PAD100  45
#define	c_T_PAD90	35
#define	c_T_PAD60   22
#define	c_T_PAD40	17

volatile unsigned char 	count2ms,
						count20ms,
						count100ms,
						count1min,
						Power_Buffer,
						temperature_Buffer,
						Power_backup =0;
volatile unsigned char  temperatureStep =0,
						temperature_backup;
volatile unsigned char  chao_caiStep = 0;
volatile unsigned char  dingshi_Cnt = 0;

volatile unsigned int	key_val,
						key_buf;
volatile unsigned char		error_power_off_cnt,
							key_mode_buff;
					
u8 u8_Key_Mode=0;

volatile unsigned char DiscretePower_Cnt = 0;
volatile unsigned char DiscretePower_Flag = 0;

bit b_2ms;
bit b_20ms;
bit b_500ms;
bit b_1min;
bit b_100ms;
bit b_power_on;//Power on flag        =0Standby    =1 Power on
bit b_flash_led;//Led flashing flag   =1 ENABLE    =0 DISABLE
bit b_fan_1min_off;//fan delay off flag


bit b_mode_chao_cai;    //Smart Mode	 	
bit b_mode_bao_tang;    //Simmer Mode	 =1 ENABLE
bit b_mode_huo_guo;		//HotPot Mode	 =1 ENABLE
bit b_mode_jian_zha;	//Frying Mode	 =1 ENABLE
bit b_mode_zheng_zhu;	//Boil Mode		 =1 ENABLE
bit b_mode_wen_huo;		//Slow fire Mode =1 ENABLE  
bit b_mode_ding_shi;    //Timer Mode     =1 ENABLE

bit b_mode_bao_chao;	//Saute Mode     =1 ENABLE
bit b_mode_zan_ting;	//Pause mode      =1 ENABLE

bit b_no_pan;			//1:no pan  0:have pan
bit b_pan_restart;		//no pan recovery Mode 
bit b_Key_Update; 		//1 update key  
bit	b_error_happen;		// error happen  flag  
const unsigned char power[]={6,15,30,50,60,70,80,90,100};//Corresponding power*20
						//{120W,300W,600W,900W,1200W,1400W,1600W,1800W,2000W}
const unsigned char temperature[]={60,80,100,120,140,160,180,200,220,240};//temperature
void Key_Service(u16 key_temp);
void Error_Code_Service();
void Display_Service(u8 Key_Mode_Temp );
void Cooker_menu(void);

void clear_mode()
{
	b_mode_chao_cai   = 0;    			
	b_mode_bao_tang   = 0;    	
	b_mode_huo_guo    = 0;			
	b_mode_jian_zha   = 0;			
	b_mode_zheng_zhu  = 0;		
	b_mode_wen_huo    = 0;			
	b_mode_ding_shi   = 0;    		
	b_mode_bao_chao   = 0;			
	
	b_mode_zan_ting   = 0;	
}

//==============================================
//**********************************************
//==============================================
void USER_PROGRAM_INITIAL()
{
	u8 i=0;
	IOinit();
	timerinit();
	I2C_Init();
	UI_Init();
	_emi=1;	
/*******************************************/
//全亮LED
/*******************************************/
	all_led();	
	display_num(8888);

	for(i=0;i<30;i++)
	{
		GCC_CLRWDT();
		GCC_DELAY(50000);
	}
	
/*******************************************/
//全滅LED
/*******************************************/
	clear_led();
	xms[0]=11;
	xms[1]=11;
	xms[2]=11;
	xms[3]=11;	

	b_led_switch=1;	//When the power is on, the LED will be turned off, and then it will enter the standby mode, and the switch LED will flash
	b_power_on=0;	//Power on standby
	b_flash_led=1;	//Switch LED flashes	
	b_error_happen=0;
	error_power_off_cnt=0;
	key_mode_buff=0;
}

//==============================================
//**********************************************
//==============================================
void USER_PROGRAM()
{

	GCC_CLRWDT();
	GET_KEY_BITMAP();
	key_buf=DATA_BUF[0]+(DATA_BUF[1]<<8);	
	Key_Service(key_buf);

	if(b_100ms==1)
	{
		b_100ms=0;		
		Error_Code_Service();
		Display_Service(u8_Key_Mode);
		I2cTimeOUT();
		Cooker_menu();
	}
	if(b_500ms==1)
	{	
		b_500ms=0;
		//When power on and standby, switch the LED light to flash
		if(b_error_happen==1)error_power_off_cnt++;
		
		if(b_power_on==0 && b_flash_led==1)
		{
			b_led_switch=~b_led_switch;	
		}

		//test
//		IH_Status_App.flagBit.NoPan=~IH_Status_App.flagBit.NoPan;
	}
}
/*按鍵處理*/
void Key_Service(u16 key_temp)
{
	u8 Error_Code_Temp=0;
 	Error_Code_Temp=IH_Status_App.flagBit.error;
 	
	if(key_val!=key_temp)
    {
    	key_val=key_temp;
    	if((key_val== 0x200)||(b_error_happen == 0))
    	{
	        switch(key_val)
	        {	case 0x008:	//  K1
	        
	        	if(b_power_on==0)
				{
					b_power_on=1;	
					ControlSet_App.flagBit.on_off=1;	//Power on
					ControlSet_App.flagBit.fan=1;		//turn on fan
					b_fan_1min_off=0;
					IH_Status_App.flagBit.error=0;
					b_led_switch=1;	//Switch LED light is on
					b_flash_led=0;	//Stop flashing
					xms[0]=13;
					xms[1]=13;
					xms[2]=13;
					xms[3]=13;	//Digital tube display“----”
				}
				else
				{
					ControlSet_App.flagBit.on_off=0;	//Power down					
					b_fan_1min_off=1;				//1min delay to turn off the fan
					count1min = 0;					//1min timer start

					PowerStep=0;//Clear power setting
					clear_mode();
					clear_led();
					xms[0]=11;
					xms[1]=11;
					xms[2]=11;
					xms[3]=11;		//Turn off all LEDs
					b_power_on=0;	//Power on standby
					b_flash_led=1;	//Switch LED flashes
				}
				
					u8_Key_Mode=MODE_NONE;
					ControlSet_App.flagBit.beep=BEEP_200MS;			//BEEP_200MS
	     
	        		break;
	        		//------------------------------------------------
	        	case 0x004:	//	K2
	        		 ControlSet_App.flagBit.beep=1;	
	        		u8_Key_Mode=BAOCAO;
	        		b_Key_Update=1;
	        		break;
	        		//------------------------------------------------
	        	case 0x002:	//	K3
	        	 	key_mode_buff=u8_Key_Mode;
	        		u8_Key_Mode=PAUSE;
	        		if(b_mode_chao_cai==1||b_mode_jian_zha==1||b_mode_huo_guo==1 || b_mode_zheng_zhu==1 || b_mode_wen_huo==1 || b_mode_bao_chao==1|| b_mode_bao_tang==1)	
	        		   b_Key_Update=1;	
	        		break;
	        		//------------------------------------------------

	        	case 0x001:	//“+”	K4
	        	    ControlSet_App.flagBit.beep=1;					
					if(b_mode_ding_shi == 1)
					{
						if(b_mode_chao_cai==0&&b_mode_jian_zha==0&&b_mode_huo_guo==0 && b_mode_zheng_zhu==0 && b_mode_wen_huo==0 && b_mode_bao_chao==0&& b_mode_bao_tang==0)
						{
							if(dingshi_Cnt<240) 
							{
							   dingshi_Cnt += 10;
							}
						   	else if(dingshi_Cnt>=240) 
						   	{
						   		dingshi_Cnt = 10;
						   	}
					        _emi=0;
							display_num(dingshi_Cnt);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							if(xms[1]==0)
							{
								xms[1]=11;
							}
							_emi=1;							
						}
					} 
					else
					{
						if(b_mode_chao_cai==1 || b_mode_bao_chao==1 || b_mode_huo_guo==1 || b_mode_wen_huo==1)
						{
							if(b_mode_wen_huo==1)
							{
								if(Power_Buffer>=2)Power_Buffer=2;
								else Power_Buffer++;
							}
							else
							{
								if(Power_Buffer>=8)Power_Buffer=8;
								else Power_Buffer++;
							}
							
							PowerStep=power[Power_Buffer];
							_emi=0;
							display_num(PowerStep*20);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							_emi=1;
							ControlSet_App.flagBit.beep=BEEP_200MS;						//BEEP_200MS
						} 
						else if(b_mode_jian_zha==1)
						{
							if(temperature_Buffer>= 9) temperature_Buffer = 9;
							else
							  temperature_Buffer++;
					        temperatureStep = temperature[temperature_Buffer];
					        _emi=0;
							display_num(temperatureStep);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							if(xms[1]==0)
							{
								xms[1]=11;
							}
							_emi=1;
						}
						else if(b_mode_zheng_zhu == 1|| b_mode_bao_tang==1 )
						{
							if(dingshi_Cnt<240) 
							{
							   dingshi_Cnt += 10;
							}
						   	else if(dingshi_Cnt>=240) 
						   	{
						   		dingshi_Cnt = 10;
						   	}
					        _emi=0;
							display_num(dingshi_Cnt);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							if(xms[1]==0)
							{
								xms[1]=11;
							}
							_emi=1;
						} 	
					}		
	        		break;
	        		//------------------------------------------------
	        	case 0x080:	//“-”  K5
	        	    ControlSet_App.flagBit.beep=1;				
					if(b_mode_ding_shi == 1)
					{
						if(b_mode_chao_cai==0&&b_mode_jian_zha==0&&b_mode_huo_guo==0 && b_mode_zheng_zhu==0 && b_mode_wen_huo==0 && b_mode_bao_chao==0&& b_mode_bao_tang==0)
						{
							if(dingshi_Cnt>10) 
							{
							   dingshi_Cnt -= 10;
							}
						   	else if(dingshi_Cnt==10) 
						   	{
						   		dingshi_Cnt = 240;
						   	}
					        _emi=0;
							display_num(dingshi_Cnt);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							if(xms[1]==0)
							{
								xms[1]=11;
							}
							_emi=1;							
						}
					}
					else
					{
						if(b_mode_chao_cai==1|| b_mode_bao_chao==1 || b_mode_huo_guo==1 || b_mode_wen_huo==1)
						{
							if(Power_Buffer<1)Power_Buffer=0;
							else Power_Buffer--;
							PowerStep=power[Power_Buffer];
							_emi=0;
							display_num(PowerStep*20);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							_emi=1;
							
							ControlSet_App.flagBit.beep=BEEP_200MS;				//BEEP_200MS
						}
						else if(b_mode_jian_zha==1)
						{
							if(temperature_Buffer<1) temperature_Buffer = 0;
							else
							  temperature_Buffer--;
					        temperatureStep = temperature[temperature_Buffer];
					        _emi=0;
							display_num(temperatureStep);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							if(xms[1]==0)
							{
								xms[1]=11;
							}
							_emi=1;
						}
						else if(b_mode_zheng_zhu == 1||b_mode_bao_tang==1 )
						{
							if(dingshi_Cnt>10) 
							{
							   dingshi_Cnt -= 10;
							}
						   	else if(dingshi_Cnt==10) 
						   	{
						   		dingshi_Cnt = 240;
						   	}
					        _emi=0;
							display_num(dingshi_Cnt);
							if(xms[0]==0)
							{
								xms[0]=11;
							}
							if(xms[1]==0)
							{
								xms[1]=11;
							}
							_emi=1;
						}						
					}
	        		break;
	        		//------------------------------------------------
	        	case 0x040:	//	K6
	        		 ControlSet_App.flagBit.beep=1;	
	        		if(b_mode_zheng_zhu==1&&b_mode_bao_tang==1)
	        		{
	        		  u8_Key_Mode=DINGSHI;
	        		  b_Key_Update=1;
	        		}
	        		break;
	        	case 0x020:	//	K7   
	        		 ControlSet_App.flagBit.beep=1;	     	
	        		u8_Key_Mode=HUOGUO;   
	        		b_Key_Update=1;    		
	        		break;	
	        	case 0x010:	//	K8    
	        		 ControlSet_App.flagBit.beep=1;						
	        		u8_Key_Mode=CHAOCAI;
	        		chao_caiStep++;
	        		if(chao_caiStep>4)		//
	        		{
	        		   chao_caiStep = 0;
	        		}
	        		b_Key_Update=1;
	        		break; 
	        		//------------------------------------------------
	        	
	        	default:
	        		break;
	        }    		
    	}

    }
   
}

//Error Code Service
void Error_Code_Service()
{
 	u8 Error_Code_Temp=0;
 	//test
//	IH_Status_App.flagBit.error=10;
 	Error_Code_Temp=IH_Status_App.flagBit.error;
 	if(1==b_power_on)
 	{
		b_fan_1min_off=0;	
	    //========error code
	    if(Error_Code_Temp )  
	    {
	    	b_error_happen=1;		//  set error happen flag
			// Display error code Shut down	
			switch (Error_Code_Temp)
			{
				case ERROR_RESERVED :
					xms[0]=11;
					xms[1]=12;
					xms[2]=1;
					xms[3]=11;	//Digital tube display“E1”					
				break;
				//-------------------				    
				case ERROR_CIRCUIT:
					xms[0]=11;
					xms[1]=12;
					xms[2]=2;
					xms[3]=11;	//Digital tube display“E2”					
				break;
				//-------------------
				case ERROR_IGBT_OVER_TMP:
					xms[0]=11;
					xms[1]=12;
					xms[2]=3;
					xms[3]=11;	//Digital tube display“E3”					
				break;
				//-------------------	
				case ERROR_IGBT_NTC:
					xms[0]=11;
					xms[1]=12;
					xms[2]=4;
					xms[3]=11;	//Digital tube display“E4”					
				break;
				//-------------------	
				case ERROR_PAN_OVER_TMP:
					xms[0]=11;
					xms[1]=12;
					xms[2]=5;
					xms[3]=11;	//Digital tube display“E5”					
				break;
				//-------------------	
				case ERROR_PAN_NTC:
					xms[0]=11;
					xms[1]=12;
					xms[2]=6;
					xms[3]=11;	//Digital tube display“E6”					
				break;
				//-------------------					
				case ERROR_OCP:
					xms[0]=11;
					xms[1]=12;
					xms[2]=7;
					xms[3]=11;	//Digital tube display“E7”					
				break;
				//-------------------					
				case ERROR_OVP:
					xms[0]=11;
					xms[1]=12;
					xms[2]=8;
					xms[3]=11;	//Digital tube display“E8”					
				break;
				//-------------------					
				case ERROR_UVP:
					xms[0]=11;
					xms[1]=12;
					xms[2]=9;
					xms[3]=11;	//Digital tube display“E9”					
				break;	
				//-------------------
				case ERROR_I2C:
					xms[0]=11;
					xms[1]=12;
					xms[2]=14;
					xms[3]=11;	//Digital tube display“Ea”					
				break;						
				//-------------------
				default:
				break;				
								
			}	
			 ControlSet_App.flagBit.on_off=0;
			 PowerStep=0;
	    }
	    if(error_power_off_cnt==360)		//	360*0.5s=3min
			{
				/*Error code power down processing*/
				ControlSet_App.flagBit.on_off=0;	//power down
		 		ControlSet_App.flagBit.fan=0;
		 	//	b_error_happen=0;
				clear_mode();
				clear_led();
				xms[0]=11;
				xms[1]=11;
				xms[2]=11;
				xms[3]=11;		//Turn off all LEDs
				b_power_on=0;
				b_flash_led=1;	//Switch LED flashes
				error_power_off_cnt=0;
				u8_Key_Mode=MODE_NONE;
				ControlSet_App.flagBit.beep=BEEP_1000MS;			//BEEP_1000MS
			}
	   	 if(key_buf==0x008&&b_error_happen==1)			// turn on/off power 
	    	{
	    		
	        	if(b_power_on==0)
				{	b_error_happen=0;
					b_power_on=1;	
					ControlSet_App.flagBit.on_off=1;	//Power on
					ControlSet_App.flagBit.fan=1;		//turn on fan
					b_fan_1min_off=0;
					IH_Status_App.flagBit.error=0;
					b_led_switch=1;	//Switch LED light is on
					b_flash_led=0;	//Stop flashing
					xms[0]=13;
					xms[1]=13;
					xms[2]=13;
					xms[3]=13;	//Digital tube display“----”
				}
				else
				{
					ControlSet_App.flagBit.on_off=0;	//Power down					
					b_fan_1min_off=1;				//1min delay to turn off the fan
					count1min = 0;					//1min timer start
					IH_Status_App.flagBit.error=0;
					PowerStep=0;//Clear power setting
					clear_mode();
					clear_led();
					xms[0]=11;
					xms[1]=11;
					xms[2]=11;
					xms[3]=11;		//Turn off all LEDs
					b_power_on=0;	//Power on standby
					b_flash_led=1;	//Switch LED flashes
				}
				
					u8_Key_Mode=MODE_NONE;
					ControlSet_App.flagBit.beep=BEEP_200MS;			//BEEP_1000MS
	    	}
	    //========Cookware inspection display
	    if(u8_Key_Mode)
	    {
		    if(1==IH_Status_App.flagBit.NoPan) //No pan
			{
				// Display error code power down
				xms[0]=11;
				xms[1]=12;
				xms[2]=0;
				xms[3]=11;	//Digital tube display“e0”
				b_no_pan=1;
//				if(u8_Key_Mode==PAUSE)u8_Key_Mode=key_mode_buff;   //clear PAUSE MODE
				Power_backup=Power_Buffer;				//Power backup
				temperature_backup=temperature_Buffer;  //Temperature backup
				b_pan_restart=0;
				b_error_happen=1;
			}
		    else if(1==b_no_pan)	//Potless recovery
		    {
		    	//Recovery
		    	b_no_pan=0;
		    //	PowerStep=power[Power_Buffer];   
		    	b_pan_restart=1;	//Restore set power with pot
		    	b_Key_Update=1;     //There are button updates to update the display
				b_error_happen=0;
		    }				    	
	    }
	    else
	    {
	    	b_no_pan=0;
	    }	
 	}
 	else  //Power Down Clear flag   
 	{
 		IH_Status_App.flagBit.NoPan=0;
 		IH_Status_App.flagBit.error=0;
 		
 		b_error_happen=0;
		ControlSet_App.flagBit.on_off=0;	//Power Down
	 	b_fan_1min_off=1;				//1min delay to turn off the fan
	//	count1min = 0;
		PowerStep=0;//Clear power setting
		clear_mode();
		clear_led();
		xms[0]=11;
		xms[1]=11;
		xms[2]=11;
		xms[3]=11;		//Turn off all LEDs
		b_flash_led=1;	//Switch LED flashes
	//	error_power_off_cnt=0;
 	}

}

void Display_Service(u8 Key_Mode_Temp )
{
	if(1==b_Key_Update)		//Update with button
	{
		b_Key_Update=0;
		ControlSet_App.flagBit.beep=1;				
		ControlSet_App.flagBit.fan=1;
		switch(Key_Mode_Temp)
		{
			case CHAOCAI:
			if(b_power_on==1)
			{
				clear_led();
				clear_mode();
				b_mode_chao_cai=1;	//Smart mode

				b_led_gong_lv=1;		//Power indicator lights
				if(chao_caiStep == 1)		
				{			
					if(b_power_on==1)		
					{
						b_led_chao_cai=1;	
						if(b_pan_restart==0)
							Power_Buffer=7;				//1800W
						else
						{
							Power_Buffer=Power_backup;//Restore set power with pot
							b_pan_restart=0;
						}
					}				
					PowerStep=power[Power_Buffer];	
					display_num(PowerStep*20);				
				}		
				else if(chao_caiStep == 2)
				{
					if(b_power_on==1)		//
					{
						clear_led();
						clear_mode();
						b_mode_wen_huo=1;		//
						b_led_wen_huo=1;		//
						b_led_gong_lv=1;		//Power indicator lights					
						if(b_pan_restart==0)
								Power_Buffer=1;				//300W
						else
						{
							Power_Buffer=Power_backup;//Restore set power with pot
							b_pan_restart=0;
						}
						PowerStep=power[Power_Buffer];	
						_emi=0;
						display_num(PowerStep*20);
						xms[0]=11;	//
						_emi=1;
					}	
					break;	
					//--------------------	

				}
				else if(chao_caiStep == 3) 
				{
					if(b_power_on==1)			//
					{
						clear_led();
						clear_mode();
						b_mode_zheng_zhu = 1;		
						b_led_bao_tang=1;	
						b_led_ding_shi=1;
						//b_led_gong_lv=1;						
						if(b_pan_restart==0)
							Power_Buffer=7;				//
						else
						{
							Power_Buffer=Power_backup;//
							b_pan_restart=0;
						}	
						PowerStep=power[Power_Buffer];	
						count1min = 0;//
		                b_1min = 0;
						if(b_mode_ding_shi ==0)
					      dingshi_Cnt =30;
						_emi=0;
						display_num(dingshi_Cnt);
					    if(xms[0]==0)
						{
							xms[0]=11;//
						}
						if(xms[1]==0)
						{
							xms[1]=11;//
						}	
						_emi=1;
					}		
					break;	
					//--------------------	

				}
				else if(chao_caiStep == 4)
				{
					if(b_power_on==1)			//
					{
						clear_led();
						clear_mode();
						b_mode_zheng_zhu = 1;		
						b_led_zheng_zhu=1;	
						b_led_ding_shi=1;
						//b_led_gong_lv=1;			
						if(b_pan_restart==0)
							Power_Buffer=7;				//
						else
						{	
							Power_Buffer=Power_backup;//Restore set power with pot
							b_pan_restart=0;
						}
						PowerStep=power[Power_Buffer];	
						count1min = 0;//
		                b_1min = 0;
						if(b_mode_ding_shi ==0)
					      dingshi_Cnt =30;
						_emi=0;
						display_num(dingshi_Cnt);
					    if(xms[0]==0)
						{
							xms[0]=11;//
						}
						if(xms[1]==0)
						{
							xms[1]=11;//
						}	
						_emi=1;
					}		
					break;	
					//--------------------
				}
				else if(chao_caiStep == 0) 
				{
					if(b_power_on==1)		//
					{
						clear_led();
						clear_mode();
						b_mode_jian_zha=1;
						b_led_jian_zha=1;
						b_led_wen_du=1;
						Power_Buffer=4;  //
						PowerStep=power[Power_Buffer];	
						
						if(b_pan_restart==0)
							temperature_Buffer = 5;//	
						else
						{
							temperature_Buffer=temperature_backup;
							b_pan_restart=0;
						}
						temperatureStep = temperature[temperature_Buffer];
						_emi=0;
						display_num(temperatureStep);
						if(xms[0]==0)
						{
							xms[0]=11;//
						}
						if(xms[1]==0)
						{
							xms[1]=11;//
						}
						_emi=1;
						
					}				
				}
	
			}		
			break;	
			//--------------------
			case HUOGUO:
			if(b_power_on==1)
			{
				clear_led();
				clear_mode();
				b_mode_huo_guo=1;	//
				b_led_huo_guo=1;
				b_led_gong_lv=1;
				
				if(b_pan_restart==0)
						Power_Buffer=7;				//	
				else
				{
					Power_Buffer=Power_backup;//Restore set power with pot
					b_pan_restart=0;
				}
				PowerStep=power[Power_Buffer];	
				_emi=0;
				display_num(PowerStep*20);
				_emi=1;
			}		
			break;	
			//--------------------

			case DINGSHI: //定時
//				clear_led();
//				clear_mode();
				b_mode_ding_shi = ~b_mode_ding_shi;
				b_led_ding_shi=~b_led_ding_shi;	
				count1min = 0;//
                b_1min = 0;
				if(b_mode_ding_shi == 0)
				{
					xms[0]=13;
					xms[1]=13;
					xms[2]=13;
					xms[3]=13;	//Digital tube display“----”					
				}
				else if(b_mode_ding_shi == 1)
				{
					_emi=0;
					dingshi_Cnt = 10;
					display_num(dingshi_Cnt);
					if(xms[0]==0)
					{
						xms[0]=11;//
					}
					if(xms[1]==0)
					{
						xms[1]=11;//
					}
					_emi=1;						
				}
			  
			break;	
			//--------------------
			case BAOCAO:		
			if(b_power_on==1)
			{
				clear_led();
				clear_mode();
				b_mode_bao_chao=1;			//
				b_led_bao_chao=1;
				b_led_gong_lv=1;
				
				if(b_pan_restart==0)
						Power_Buffer=8;				//	
				else
				{
					Power_Buffer=Power_backup;//Restore set power with pot
					b_pan_restart=0;
				}
				PowerStep=power[Power_Buffer];	
				_emi=0;
				display_num(PowerStep*20);
				_emi=1;
			}       				
			break;	
			//--------------------

			case DOWN:
				
			break;	
			//--------------------			
			case UP:
		
			break;	
			//--------------------	
			case PAUSE:
			if(b_power_on==1)
			{
				u8_Key_Mode=key_mode_buff;
				b_mode_zan_ting=~b_mode_zan_ting;	//Pause mode
				b_led_zan_ting=~b_led_zan_ting;	//Pause LED lights
			
				if(b_mode_zan_ting ==1)
	            {
	               PowerStep = 0;	
	               ControlSet_App.flagBit.on_off=0;	//Power down
	            }
	            else
	            {
	               PowerStep=power[Power_Buffer];
	               ControlSet_App.flagBit.on_off=1;	//Power on	
	            }
			}
			  
			break;	
			//--------------------	
			case ON_OFF:
	
			break;
			//--------------------			
			default:
			break;				
		}
		if(b_mode_ding_shi == 1) //
		{
			b_led_ding_shi = 1;
			_emi=0;
			display_num(dingshi_Cnt);
			if(xms[0]==0)
			{
				xms[0]=11;//
			}
			if(xms[1]==0)
			{
				xms[1]=11;//
			}
			_emi=1;	
			PowerStep = 0;  //
		}
		if(b_power_on == 1&&b_mode_zan_ting == 0)		
		{
				 PowerStep=power[Power_Buffer];
	             ControlSet_App.flagBit.on_off=1;
		
		}

	}
}
void Cooker_menu(void)
{
   	if(b_mode_zheng_zhu ==1 ||(b_mode_bao_tang==1))			
   	{
   		if(b_1min == 1) 
   		{
   		   b_1min = 0;
   		   if(dingshi_Cnt>=1)
   		   {
			   	 dingshi_Cnt--;
		   	 	_emi=0;
				display_num(dingshi_Cnt);
			    if(xms[0]==0)
				{
					xms[0]=11;//
				}
				if(xms[1]==0)
				{
					xms[1]=11;//
				}	
				_emi=1;
   		   }   
   		   else if(dingshi_Cnt == 0)
   		   {
   		     	ControlSet_App.flagBit.on_off=0;	//power down
   		     	b_fan_1min_off=1;				//1min delay to turn off the fan
				count1min = 0;					//
				PowerStep=0;//Clear power setting
				clear_mode();
				clear_led();
				xms[0]=11;
				xms[1]=11;
				xms[2]=11;
				xms[3]=11;		//Turn off all LEDs
				b_power_on=0;	//Power on standby
				b_flash_led=1;	//Switch LED flashes	
   		   }	
   		}
   	}
   	if(b_mode_ding_shi == 1) 					//
	{	
		if(b_mode_chao_cai==1||b_mode_jian_zha==1||b_mode_huo_guo==1 || b_mode_zheng_zhu==1 || b_mode_wen_huo==1 || b_mode_bao_chao==1|| b_mode_bao_tang==1)	
   		{
	   		if(b_1min == 1)
	   		{
	   		   b_1min = 0;
	   		   if(dingshi_Cnt>=1)
	   		   {
				   	 dingshi_Cnt--;
			   	 	_emi=0;
					display_num(dingshi_Cnt);
				    if(xms[0]==0)
					{
						xms[0]=11;//
					}
					if(xms[1]==0)
					{
						xms[1]=11;//
					}	
					_emi=1;
	   		   }   
	   	    else if(dingshi_Cnt == 0)
	   		   {
	   		   	    b_mode_ding_shi = 0;
	   		   	    b_led_ding_shi = 0;
					b_Key_Update=1;  //
	   		   }	
	   		}   			
   		}
	}
}

void __attribute((interrupt(0x14))) timer_ISR(void)  // 0.5ms TIMER interrupt service routine
{
	count2ms++;
	if(count2ms>=4)  //2ms
	{
		display();		
		count2ms=0;
		b_2ms=1;
		count100ms++;
		count20ms++;
		if(count20ms==10)  //2*10=20ms
		{
			b_20ms=1;	
		}
		if((count100ms %50==0) &&(count100ms!=0))  //100ms
		{
			b_100ms=1;	
		}
		if(count100ms>=250)  //500ms
		{
			count1min++;
			b_500ms=1;
			count100ms=0;
			if(ControlSet_App.flagBit.on_off == 1)//Power on
			{		
						u8_ModeSet=1;				//LOW POWER TEST
		
			}
			else if(ControlSet_App.flagBit.on_off == 0)//Power down
			{
			  	DiscretePower_Cnt = 0;
			    DiscretePower_Flag = 0;	
			    u8_ModeSet=1;
			}
		
		}
		if(count1min>=120) //1 minute counter
		{
		   count1min = 0;
		   b_1min = 1;	
		   if(b_fan_1min_off==1&&b_power_on==0)
		  	 {
		   		ControlSet_App.flagBit.fan=0;			//Turn off the fan with a delay of 1min
		   		
		   	 }
		   
		}
	}
}

