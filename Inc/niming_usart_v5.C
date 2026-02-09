#include "niming_usart_v5.h"
//#include <hic.h>
//#include <string.h>
//#include "function.h"
#include "stm32f3xx_hal.h"
//#include "smcpos.h"


unsigned char NIMING_DPY[]={0xAA,0x10,0xAF,0xF1,niming_data_cnt,0,0,0,0,0,0,0};
unsigned char NIMING_DATA_POINTER=0;//数组指针
unsigned char niming_send_rate=0;//帧发送频率
union send1 s1;
unsigned short sum0 =  0xAA + 0x10 + 0xAF + 0xF1 + 0x04;
unsigned short sum1;

//unsigned char ii=0;
//int a = 0x2345;

//void usart_initial(void)
//{
//		b4Pgsel	=	PAGESEL;

//	TMOD|=0x20;//定时器初始化，8位自动重装
//	TH1=250;//波特率设置为115200
//	TL1=250;
////	T1PS=1;
//	PFCON|=0x04;//串口初始化
//	TR1=1;//启动定时器
//	SM0=0;//串口模式选择
//	SM1=1;
//	REN=1;//允许接受
//	TI = 0;//清楚中断标记位
////	EA=0;
////	ES=1;//中断使能
//	PAGESEL	=	b4Pgsel;

//}
void niming_get(unsigned	long *a)//&Iab.qI_Component1; &hElAngle; STO_PLL_M1._Super.hAvrMecSpeed01Hz
{
		//unsigned char *p;
	unsigned	long *p;
//	NIMING_DPY[10]=0;
		//niming_send_rate++;
//	if(NIMING_DATA_POINTER==0&&niming_send_rate==2)
//	
/*
		if(niming_send_rate>=250)//更新发送数据的频率
		{
			p=(unsigned char *)a;//电流
			NIMING_DPY[4]=(unsigned char)(*(p));//gaowei
			NIMING_DPY[5]=(unsigned char)(*(p+1));//diwei
			
	//		p=(unsigned char *)b;//电角度
			NIMING_DPY[6]=(unsigned char)(*(p+2));//gaowei
			NIMING_DPY[7]=(unsigned char)(*(p+3));//diwei
	//		
	//		p=(unsigned char *)c;//速度
	//		NIMING_DPY[8]=(unsigned char)(*(p+1));//gaowei
	//		NIMING_DPY[9]=(unsigned char)(*(p));//diwei
	//		NIMING_DPY[9]=niming_send_rate;//记录多少个中断发送一帧，目前发现是7个
	//		NIMING_DPY[10]=niming_send_rate;
			niming_send_rate=0;//清零，重新计数
			TXB = NIMING_DPY[0];//启动输出
		}
		*/
		if(USART1->ISR&0x00000080)//如果数据被移入发送寄存器
		{
			//TRMT = 0;//清除中断标记为
			NIMING_DATA_POINTER++;
		
			if(NIMING_DATA_POINTER>niming_send_cnt+5)//判断是否发送完
			{
				
				NIMING_DATA_POINTER=0;
				//p=(unsigned char *)a;//电流
				p = a;
		//			UART4->DR = NIMING_DPY[NIMING_DATA_POINTER];
				/*
				 
				NIMING_DPY[7]=(*p);//gaowei
				NIMING_DPY[6]=(*p)>>8;//diwei
				NIMING_DPY[5]=(*p)>>16;//gaowei
				NIMING_DPY[4]=(*p)>>24;//diwei
				*/
				NIMING_DPY[8]=s1.send_to_cp1[1];//gaowei
				NIMING_DPY[7]=s1.send_to_cp1[1]>>8;//diwei
				NIMING_DPY[6]=s1.send_to_cp1[0];//gaowei
				NIMING_DPY[5]=s1.send_to_cp1[0]>>8;//diwei
				sum1 = sum0 + NIMING_DPY[5] + NIMING_DPY[6] + NIMING_DPY[7] + NIMING_DPY[8];
				NIMING_DPY[9] = sum1;

				
				
//				NIMING_DPY[5]=*((unsigned char *)p+2);
//				NIMING_DPY[4]=*((unsigned char *)p+3);

				USART1->TDR = NIMING_DPY[0];//启动输出

		//		
		//		NIMING_DPY[10]=0;
			}
			else
			USART1->TDR = NIMING_DPY[NIMING_DATA_POINTER];//发送数据
		}
}




