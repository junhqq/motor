/**
  ******************************************************************************
  * @file    stm32f3xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  *
  * COPYRIGHT(c) 2021 STMicroelectronics
  *
  * Redistribution and use in source and binary forms, with or without modification,
  * are permitted provided that the following conditions are met:
  *   1. Redistributions of source code must retain the above copyright notice,
  *      this list of conditions and the following disclaimer.
  *   2. Redistributions in binary form must reproduce the above copyright notice,
  *      this list of conditions and the following disclaimer in the documentation
  *      and/or other materials provided with the distribution.
  *   3. Neither the name of STMicroelectronics nor the names of its contributors
  *      may be used to endorse or promote products derived from this software
  *      without specific prior written permission.
  *
  * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
  * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
  * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
  * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
  * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
  * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
  * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
  * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "stm32f3xx_hal.h"
#include "stm32f3xx.h"
#include "stm32f3xx_it.h"

/* USER CODE BEGIN 0 */
#include "niming_usart_v5.h"
#include "svpwm.h"
#include "smcpos.h"
#include "busvolt_and_temp.h"

unsigned	long send_to_cp = 100;
float fff = 100;
uint16_t speedreachthld_cnt = 0;
extern  int32_t wtemp1;
extern  int32_t wtemp2;
extern  int16_t htemp1;
//  int16_t htemp2;
extern  int32_t encoder_count;
extern	uint32_t i;

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;

/******************************************************************************/
/*            Cortex-M4 Processor Interruption and Exception Handlers         */ 
/******************************************************************************/

/**
* @brief This function handles Non maskable interrupt.
*/
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */

  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
* @brief This function handles Hard fault interrupt.
*/
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
  /* USER CODE BEGIN HardFault_IRQn 1 */

  /* USER CODE END HardFault_IRQn 1 */
}

/**
* @brief This function handles Memory management fault.
*/
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
  /* USER CODE BEGIN MemoryManagement_IRQn 1 */

  /* USER CODE END MemoryManagement_IRQn 1 */
}

/**
* @brief This function handles Pre-fetch fault, memory access fault.
*/
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
  /* USER CODE BEGIN BusFault_IRQn 1 */

  /* USER CODE END BusFault_IRQn 1 */
}

/**
* @brief This function handles Undefined instruction or illegal state.
*/
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
  /* USER CODE BEGIN UsageFault_IRQn 1 */

  /* USER CODE END UsageFault_IRQn 1 */
}

/**
* @brief This function handles System service call via SWI instruction.
*/
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
* @brief This function handles Debug monitor.
*/
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
* @brief This function handles Pendable request for system service.
*/
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
* @brief This function handles System tick timer.
*/
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  HAL_SYSTICK_IRQHandler();
  /* USER CODE BEGIN SysTick_IRQn 1 */
	if(adc_cal_channel<4)//上电校准
	{
		PowerOnSequence();
	}
	else
	{
		KEY_SCAN();
			if(OpenLoop)//开环
			{
				encoder_count+=10;
				if(encoder_count>=4000)
					encoder_count=0;
				wtemp1 = encoder_count * (int32_t)(4294967295u/4000);
				wtemp2 = wtemp1 * (int32_t)7;
				htemp1 = ( int16_t )( wtemp2 / 65536 );
				hElAngle =htemp1;
				Vqd.qV_Component1=((int32_t)(2000)*890*16)/bus_volt;//2000*bus_volt/890/16;因为bus_volt放大了16倍。
//				Vqd.qV_Component1=(int32_t)(2000)*bus_volt/890/16;//2000*bus_volt/890/16;因为bus_volt放大了16倍。
				Vqd.qV_Component2=0;
			}
			else//闭环
			{
				if(key_down_flag)
				{
								hTargetSpeed += 1;				
								if(hTargetSpeed>500)
								{
									hTargetSpeed = 500;
								}
				}
				else
				{
								
								if(hTargetSpeed>150)
								{
									 hTargetSpeed -= 1;				
								}
				}
				Iqdref.qI_Component1 = PI_Controller(pPIDSpeed[0],(int32_t)(hTargetSpeed) - smc1.OmegaFltred/42);
////				Iqdref.qI_Component1 = 250;
	//			Iqdref.qI_Component2 = 2000;
				getpotvalue();
			}
	
			getbusvolt();
	}

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F3xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f3xx.s).                    */
/******************************************************************************/

/**
* @brief This function handles ADC1 and ADC2 interrupts.
*/
void ADC1_2_IRQHandler(void)
{
  /* USER CODE BEGIN ADC1_2_IRQn 0 */

  /* USER CODE END ADC1_2_IRQn 0 */
  HAL_ADC_IRQHandler(&hadc1);
  HAL_ADC_IRQHandler(&hadc2);
  /* USER CODE BEGIN ADC1_2_IRQn 1 */
//	  WRITE_REG(TIM1->SR, ~(TIM_SR_UIF));

	  //LL_ADC_ClearFlag_JEOS( ADC1 );
//  WRITE_REG(ADC1->ISR, ADC_ISR_EOSMP);
//  WRITE_REG(ADC2->ISR, ADC_ISR_EOSMP);
//	WRITE_REG(ADC1->ISR, ADC_ISR_JEOS);
//	ADC1->JSQR |= 0x00a0;
//  ADC2->JSQR |= 0x00a0;
	Iab.qI_Component1 = hadc1.Instance->JDR1;//adc1的三通道连接运放1
	Iab.qI_Component2 = hadc2.Instance->JDR1;

//HAL_ADC_Start(&hadc1);
//  HAL_ADCEx_InjectedStart_IT(&hadc1);
//	HAL_ADCEx_InjectedStart(&hadc1);
	if(adc_cal_channel==4)//上电校准
	{
		Iab.qI_Component1 = currentAoffset - Iab.qI_Component1;
		Iab.qI_Component2 = currentBoffset - Iab.qI_Component2;
		Ialphabeta = MCM_Clarke(Iab);
		//滑模观测器代码执行
		smc1.Valpha = Valphabeta.qV_Component1;
		smc1.Vbeta = Valphabeta.qV_Component2;
		if(OpenLoop)
		{
      // Initialize SMC
			/*
			smc1.Valpha = 0;
			smc1.Ealpha = 0;
			smc1.EalphaFinal = 0;
			smc1.Zalpha = 0;
			smc1.EstIalpha = 0;
			smc1.Vbeta = 0;
			smc1.Ebeta = 0;
			smc1.EbetaFinal = 0;
			smc1.Zbeta = 0;
			smc1.EstIbeta = 0;
			smc1.Ialpha = 0;
			smc1.IalphaError = 0;
			smc1.Ibeta = 0;
			smc1.IbetaError = 0;
			smc1.Theta = 0;
			smc1.Omega = 0;		
			if(key_down_flag)手动切入闭环
			{
					Theta_error = hElAngle - smc1.Theta;
					OpenLoop = 0;
			}
			*/
			if(smc1.OmegaFltred>900)//开环速度达到一定值时，切入闭环。
			{
				speedreachthld_cnt++;
				if(speedreachthld_cnt>5000)
				{
					speedreachthld_cnt = 0;
					Theta_error = hElAngle - smc1.Theta;
					OpenLoop = 0;
					
				}
			}


		}
		else
		{
			hElAngle = thetaElectrical;
			Iqd = MCM_Park(Ialphabeta,hElAngle);//
			Vqd.qV_Component1 =  PI_Controller(pPIDIq[0],(int32_t)(Iqdref.qI_Component1) - Iqd.qI_Component1);
			Vqd.qV_Component2 =  PI_Controller(pPIDId[0],(int32_t)(Iqdref.qI_Component2) - Iqd.qI_Component2);
			//Vqd.qV_Component2 = 0;
		}

		Valphabeta = MCM_Rev_Park( Vqd, hElAngle);
		PWMC_SetPhaseVoltage( &PWM_Function_var, Valphabeta );
		smc1.Ialpha = Ialphabeta.qI_Component1;
		smc1.Ibeta = Ialphabeta.qI_Component2;
		SMC_Position_Estimation_Inline (&smc1);
		
	}
//		HAL_ADC_Start(&hadc1);
	//	HAL_ADC_Start_IT(&hadc1);
//	s1.send_to_cp1[0] = bus_volt>>4;
//	s1.send_to_cp1[0] = Iqd.qI_Component1;//smc1.OmegaFltred thetaElectrical 
	s1.send_to_cp1[0] = smc1.OmegaFltred/7;//smc1.OmegaFltred thetaElectrical Theta_error
	s1.send_to_cp1[1] = hElAngle;//Iab.qI_Component2  hElAngle OpenLoop pot_value bus_volt
	niming_get(&(s1.send_to_cp));//send_to_cp


  /* USER CODE END ADC1_2_IRQn 1 */
}

/**
* @brief This function handles TIM1 break and TIM15 interrupts.
*/
void TIM1_BRK_TIM15_IRQHandler(void)
{
  /* USER CODE BEGIN TIM1_BRK_TIM15_IRQn 0 */

  /* USER CODE END TIM1_BRK_TIM15_IRQn 0 */
  HAL_TIM_IRQHandler(&htim1);
  /* USER CODE BEGIN TIM1_BRK_TIM15_IRQn 1 */

  /* USER CODE END TIM1_BRK_TIM15_IRQn 1 */
}

/**
* @brief This function handles TIM3 global interrupt.
*/
void TIM3_IRQHandler(void)
{
  /* USER CODE BEGIN TIM3_IRQn 0 */

  /* USER CODE END TIM3_IRQn 0 */
  HAL_TIM_IRQHandler(&htim3);
  /* USER CODE BEGIN TIM3_IRQn 1 */

  /* USER CODE END TIM3_IRQn 1 */
}

/**
* @brief This function handles EXTI line[15:10] interrupts.
*/
void EXTI15_10_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI15_10_IRQn 0 */

  /* USER CODE END EXTI15_10_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_13);
  /* USER CODE BEGIN EXTI15_10_IRQn 1 */

  /* USER CODE END EXTI15_10_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
