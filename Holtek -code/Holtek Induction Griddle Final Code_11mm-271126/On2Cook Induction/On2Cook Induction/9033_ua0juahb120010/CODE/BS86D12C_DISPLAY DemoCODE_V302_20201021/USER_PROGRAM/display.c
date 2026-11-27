#include "INCLUDE.h"

const unsigned char code[]={0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x07,0x7f,0x6f,0x39,0x00,0x79,0x40,0x77};
						//   0     1    2   3    4     5    6   7    8    9    E         E	   -  a
						//	 0	   1    2   3    4    5    6    7     8   9     10   11   12   13 14
volatile unsigned char xms[4];//Characters or numbers displayed
volatile unsigned char Display_cnt;
volatile bit b_led_chao_cai;

volatile bit b_led_bao_tang;
volatile bit b_led_huo_guo;
volatile bit b_led_jian_zha;
volatile bit b_led_zheng_zhu;
volatile bit b_led_wen_huo;
volatile bit b_led_ding_shi;
volatile bit b_led_bao_chao;
volatile bit b_led_wen_du;
volatile bit b_led_gong_lv;
volatile bit b_led_zan_ting;
volatile bit b_led_switch;

void display_num(unsigned int i)	//Digital tube splits 4 digits
{
//	xms[0]=i/1000;
//	xms[1]=(i%1000)/100;
//	xms[2]=(i%100)/10;
//	xms[3]=(i%10);
  unsigned int temp = 0,temp1 = 0;
  unsigned char j = 0,k = 0;
  temp = i;
  for(k=0;k<4;k++)
  {
  	if(k == 0)
  	{
  	   temp1 = 1000;  		
  	}
    else if(k == 1)
    {
       temp1 = 100;  	
    }
    else if(k == 2)
    {
        temp1 = 10;  	
    }
    else
    {
    	temp1 = 1;
    }
  	for(j=0;j<10;j++)
  	{
  	    if(temp>=temp1) 
  	    {
  	       temp -= temp1;	
  	    }
  	    else
  	    {
  	      xms[k] = j;
  	      break;
  	    }	
  	}
  }
}
void clear_led()
{
	b_led_chao_cai=0;
	b_led_bao_tang=0;

	b_led_huo_guo=0;
	b_led_jian_zha=0;
	b_led_zheng_zhu=0;
	b_led_wen_huo=0;
	b_led_ding_shi=0;
	b_led_bao_chao=0;
	b_led_wen_du=0;
	b_led_gong_lv=0;
	b_led_zan_ting=0;
	SYMBOL_F=0;
//	b_led_switch=0;
}
void all_led()
{
	b_led_chao_cai=1;

	b_led_bao_tang=1;

	b_led_huo_guo=1;
	b_led_jian_zha=1;
	b_led_zheng_zhu=1;
	b_led_wen_huo=1;
	b_led_ding_shi=1;
	b_led_bao_chao=1;
	b_led_wen_du=1;
	b_led_gong_lv=1;
	b_led_zan_ting=1;
	b_led_switch=1;
}
void display()
{
	unsigned char Segment_Temp;
	ledcom1=0;		
	ledcom2=0;		
	ledcom3=0;		
	ledcom4=0;
	ledcom5=0;
	ledcom6=0;
	SYMBOL_A=0;	
	SYMBOL_B=0;
	SYMBOL_C=0;
	SYMBOL_D=0;
	SYMBOL_E=0;
	SYMBOL_F=0;
	SYMBOL_G=0;
	SYMBOL_DOT=0;
	SYMBOL_A_c=1;	
	SYMBOL_B_c=1;
	SYMBOL_C_c=1;
	SYMBOL_D_c=1;
	SYMBOL_E_c=1;
	SYMBOL_F_c=1;
	SYMBOL_G_c=1;
	SYMBOL_DOT_c=1;
	ledcom_c1=1;	
	ledcom_c2=1;	
	ledcom_c3=1;	
	ledcom_c4=1;
	ledcom_c5=1;
	ledcom_c6=1;
	
	if(Display_cnt<4)	//Digital tube SEG
	{
		Segment_Temp=code[xms[Display_cnt]];
		if((Segment_Temp&0x01)==0x01)
		{
			SYMBOL_A_c=0;				
			SYMBOL_A=1;
		}
		if((Segment_Temp&0x02)==0x02)
		{
			SYMBOL_B_c=0;
			SYMBOL_B=1;
		}				
		if((Segment_Temp&0x04)==0x04)	
		{
			SYMBOL_C_c=0;
			SYMBOL_C=1;
		}			
		if((Segment_Temp&0x08)==0x08)
		{
			SYMBOL_D_c=0;
			SYMBOL_D=1;
		}				
		if((Segment_Temp&0x10)==0x10)
		{
			SYMBOL_E_c=0;
			SYMBOL_E=1;
		}				
		if((Segment_Temp&0x20)==0x20)
		{
			SYMBOL_F_c=0;
			SYMBOL_F=1;
		}				
		if((Segment_Temp&0x40)==0x40)
		{
			SYMBOL_G_c=0;
			SYMBOL_G=1;
		}				
		if((Segment_Temp&0x80)==0x80)	
		{
			SYMBOL_DOT_c=0;
			SYMBOL_DOT=1;
		}			
		
		
	}
	else if(Display_cnt<8)
	{
		switch(Display_cnt)
		{
			case 4:						//com5
				if(b_led_chao_cai==1)	//LED1
				{
					SYMBOL_E_c=0;
					SYMBOL_E=1;
				}
				if(b_led_wen_huo==1)	//LED2
				{
					SYMBOL_A_c=0;
					SYMBOL_A=1;
				}
				if(b_led_bao_tang==1)	//LED3
				{
					SYMBOL_DOT_c=0;
					SYMBOL_DOT=1;
				}
				if(b_led_zheng_zhu==1)	//LED4
				{
					SYMBOL_F_c=0;
					SYMBOL_F=1;
				}
				if(b_led_jian_zha==1)	//LED5
				{
					SYMBOL_G_c=0;
					SYMBOL_G=1;
				}		
				if(b_led_ding_shi==1)	//LED11
				{
					SYMBOL_D_c=0;
					SYMBOL_D=1;
				}	
				if(b_led_huo_guo==1)	//LED12
				{
					SYMBOL_C_c=0;
					SYMBOL_C=1;
				}							
				break;
			case 5:						//com6
				if(b_led_gong_lv==1)	//LED6
				{
					SYMBOL_B_c=0;
					SYMBOL_B=1;
				}		
				if(b_led_wen_du==1)		//LED7
				{
					SYMBOL_G_c=0;
					SYMBOL_G=1;
				}		
				if(b_led_zan_ting==1)	//LED8
				{
					SYMBOL_F_c=0;
					SYMBOL_F=1;
				}		
				if(b_led_bao_chao==1)	//LED9
				{
					SYMBOL_DOT_c=0;
					SYMBOL_DOT=1;
				}	
				if(b_led_switch==1)		//LED10
				{
					SYMBOL_A_c=0;
					SYMBOL_A=1;
				}		
				break;
	
			default:
				break;
		}
	}
	switch(Display_cnt)
	{
		case 0:

				{
					ledcom_c1=0;
					ledcom1=0;
				

				}
				break;
		case 1:

				{
					ledcom_c2=0;
					ledcom2=0;
					
				}
				break;
		case 2:
				{
					ledcom_c3=0;
					ledcom3=0;
				}
				break;
		case 3:
				{
					ledcom_c4=0;
					ledcom4=0;
				}	
				break;
		case 4:							//LED1~LED4
				{

					ledcom_c5=0;
					ledcom5=0;
				

				}
				break;
		case 5:
				{

					ledcom_c6=0;
					ledcom6=0;
					

				}
				break;

		default:
				break;
	}
	Display_cnt++;
	if(Display_cnt>=6)
	{
		Display_cnt=0;
	}


}
