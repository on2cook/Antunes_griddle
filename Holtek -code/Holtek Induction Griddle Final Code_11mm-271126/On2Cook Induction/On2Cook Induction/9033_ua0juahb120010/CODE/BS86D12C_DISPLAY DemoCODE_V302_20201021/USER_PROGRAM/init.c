#include "INCLUDE.h"



void IOinit()
{
	_acerl=0;
	ledcom_c1=0;
	ledcom_c2=0;
	ledcom_c3=0;
	ledcom_c4=0;
	ledcom_c5=0;
	ledcom_c6=0;
	SYMBOL_A_c=0;
	SYMBOL_B_c=0;
	SYMBOL_C_c=0;
	SYMBOL_D_c=0;
	SYMBOL_E_c=0;
	SYMBOL_F_c=0;
	SYMBOL_G_c=0;
	SYMBOL_DOT_c=0;
	_papu=0;
	_pbpu=0;
	_pcpu=0;
	_pdpu=0;
	
	_tkm2c1=00000000;		//unable touch key9/10/11/12=>pin11/12/13/14
	_tmpc=0;
}


void timerinit()  //0.5ms
{
	_ctm0c0=0x00;//fsys/4
	_ctm0c1=0xc1;//counter mode  && compare A enable 
	_ctm0al=1000&0xff;
	_ctm0ah=1000>>8;
	_ctm0ae=1;
	_ct0on=1;
}