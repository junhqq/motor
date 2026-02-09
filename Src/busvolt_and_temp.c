#include "busvolt_and_temp.h"

int16_t bus_volt;
int16_t pot_value;//电位器值


//获取母线电压
void getbusvolt(void)
{
		//设置采样通道的转换顺序
	
		//启动ADC，MODIFY_REG这个函数设置ADC_CR_ADSTART位，置零ADC_CR_BITS_PROPERTY_RS位。
		  MODIFY_REG(ADC2->CR,
             ADC_CR_BITS_PROPERTY_RS,
             ADC_CR_ADSTART);
			  /* Wait until end of regular conversion */
      while ( (READ_BIT(ADC2->ISR, ADC_ISR_EOC) == (ADC_ISR_EOC)) == 0u ) {}
			bus_volt = READ_BIT(ADC2->DR, ADC_DR_RDATA);
	
	
}
//获取电位器值
void getpotvalue(void)
{
	//启动ADC，MODIFY_REG这个函数设置ADC_CR_ADSTART位，置零ADC_CR_BITS_PROPERTY_RS位。
		  MODIFY_REG(ADC1->CR,
             ADC_CR_BITS_PROPERTY_RS,
             ADC_CR_ADSTART);
			  /* Wait until end of regular conversion */
      while ( (READ_BIT(ADC1->ISR, ADC_ISR_EOC) == (ADC_ISR_EOC)) == 0u ) {}
			pot_value = READ_BIT(ADC1->DR, ADC_DR_RDATA);

}




















