#ifndef	_ADC_H_
#define	_ADC_H_

void ADC_Init();
void AD_Convert() ;
void ADC_Start();
void ADC_Task();

extern volatile u8 ADVOL,ADIGBT,ADPAD; 
extern volatile u8 AD_Vac,AD_Iac,AD_TempPad,AD_TempIGBT,AD_DataReady;
extern volatile u8 Adrl_Buf,Adrh_Buf,Ad_ChannelIndex;
extern volatile u16 ADCUR;
#endif
