#ifndef  _INIT_H_
#define  _INIT_H_

#define ledcom1			_pd2
#define ledcom2			_pc2
#define ledcom3			_pc1
#define ledcom4			_pd0
#define ledcom5			_pd3	
#define ledcom6			_pd4					
#define ledcom_c1			_pdc2
#define ledcom_c2			_pcc2
#define ledcom_c3			_pcc1
#define ledcom_c4			_pdc0						
#define ledcom_c5			_pdc3
#define ledcom_c6			_pdc4


#define SYMBOL_A        _pa4
#define SYMBOL_B        _pa7
#define SYMBOL_C        _pc0
#define SYMBOL_D        _pd1
#define SYMBOL_E        _pc3
#define SYMBOL_F        _pa0
#define SYMBOL_G        _pd6
#define SYMBOL_DOT      _pa2                      
#define SYMBOL_A_c        _pac4
#define SYMBOL_B_c        _pac7
#define SYMBOL_C_c        _pcc0
#define SYMBOL_D_c        _pdc1
#define SYMBOL_E_c        _pcc3 
#define SYMBOL_F_c        _pac0
#define SYMBOL_G_c        _pdc6
#define SYMBOL_DOT_c      _pac2                       

void IOinit();
void timerinit();


#endif