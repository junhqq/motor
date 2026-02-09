#ifndef _BUSVOLT_AND_TEMP_
#define _BUSVOLT_AND_TEMP_

#include"stdint.h"
//#include"stm32f302xc.h"
#include "stm32f3xx_hal.h"



/* ADC registers bits groups */
#define ADC_CR_BITS_PROPERTY_RS            (ADC_CR_ADCAL | ADC_CR_JADSTP | ADC_CR_ADSTP | ADC_CR_JADSTART | ADC_CR_ADSTART | ADC_CR_ADDIS | ADC_CR_ADEN) /* ADC register CR bits with HW property "rs": Software can read as well as set this bit. Writing '0' has no effect on the bit value. */


void getbusvolt(void);
void getpotvalue(void);



extern int16_t bus_volt;
extern int16_t pot_value;//电位器值





#endif







