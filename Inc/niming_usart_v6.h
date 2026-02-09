#ifndef __USART_H
#define __USART_H

//#include "sfr.h"


void usart_initial(void);
void niming_get(unsigned	long *a);

//extern	unsigned char		b4Pgsel;
//extern int a;
#define niming_send_cnt 4				//指定要发送多少byte有效数据
#define niming_data_cnt 4				//指定一帧数据有效数据的字节数
//extern unsigned char NIMING_DPY[10];
//extern unsigned long medium;

//extern UART_HandleTypeDef huart4;
extern unsigned char NIMING_DPY[];
extern unsigned char NIMING_DATA_POINTER;
extern unsigned char niming_send_rate;//帧发送频率


union send1{
unsigned long send_to_cp;
short send_to_cp1[2];
//int16_t send_to_cp2;
};

extern union send1 s1;



#endif
