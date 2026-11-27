#ifndef  _DISPLAY_H_
#define  _DISPLAY_H_
extern volatile unsigned char xms[4];//The character or number to be displayed
extern volatile unsigned char Display_cnt;
extern volatile bit b_led_chao_cai;
//extern volatile bit b_led_re_guo;
//extern volatile bit b_led_re_you;
extern volatile bit b_led_bao_tang;
extern volatile bit b_led_huo_guo;
extern volatile bit b_led_jian_zha;
extern volatile bit b_led_zheng_zhu;
extern volatile bit b_led_wen_huo;
extern volatile bit b_led_ding_shi;
extern volatile bit b_led_bao_chao;
/*extern volatile bit b_led_shou_zhi;*/
extern volatile bit b_led_wen_du;
extern volatile bit b_led_gong_lv;
extern volatile bit b_led_zan_ting;
extern volatile bit b_led_switch;
void display_num(unsigned int i);
void display();
void Display_Service(u8 Key_Mode_Temp );
void clear_led();
void all_led();
#endif
