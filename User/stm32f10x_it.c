/**
  ******************************************************************************
  * @file    Project/STM32F10x_StdPeriph_Template/stm32f10x_it.c 
  * @author  MCD Application Team
  * @version V3.5.0
  * @date    08-April-2011
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and 
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * THE PRESENT FIRMWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
  * WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE
  * TIME. AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY
  * DIRECT, INDIRECT OR CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING
  * FROM THE CONTENT OF SUCH FIRMWARE AND/OR THE USE MADE BY CUSTOMERS OF THE
  * CODING INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
  *
  * <h2><center>&copy; COPYRIGHT 2011 STMicroelectronics</center></h2>
  ******************************************************************************
  */

/*=============================================================================
 * 文件：stm32f10x_it.c（中断服务函数文件）
 * 功能：存放所有"中断服务函数"（ISR, Interrupt Service Routine）。
 *       当芯片内部发生对应的中断事件时，CPU 会暂停当前任务，
 *       自动跳转到这里对应的函数中执行。
 *
 * 用到的知识点（初学者必懂）：
 *   1. 中断 = "插队"：比如定时器时间到了、ADC 转换完成，硬件就会"喊"CPU 来处理
 *   2. 每个中断函数的名字是固定的（如 SysTick_Handler），由启动文件
 *      startup_stm32f10x_xx.s 里的中断向量表决定，名字不能乱改
 *   3. 本项目的 DMA+ADC 方案中，数据搬运完全由硬件完成，不需要开任何中断，
 *      所以这个文件里的函数大多保持"空"状态，直接返回即可
 *   4. 空的中断函数里写 while(1) 死循环的是"错误异常"：
 *      一旦进入说明程序跑飞或出错，故意卡住方便调试时发现
 *
 * 本文件包含两类中断函数：
 *   一、Cortex-M3 内核异常处理（NMI、HardFault、SysTick 等，是内核自带的中断）
 *   二、STM32 外设中断处理（定时器、串口等，本文件模板中已用注释块示例）
 *=============================================================================*/
/* Includes ------------------------------------------------------------------*/
/* 中断函数由硬件事件触发，主循环无需主动调用。查找某个外设的处理流程时应按中断函数名搜索整个 User 目录：串口中断与串口驱动放在一起。 */

/* 初学者导读
 * 中断入口由启动文件的向量表按函数名绑定。查定时或串口响应时要同时检查外设初始化、NVIC 使能和具体处理函数所在的编译单元；并非所有处理函数都集中在此文件。
 */
#include "stm32f10x_it.h"		//包含中断函数声明头文件（对应 stm32f10x_it.h）
#include "ultrasonic.h"  /* 引入ultrasonic.h中的接口与类型。 */

/** @addtogroup STM32F10x_StdPeriph_Template
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M3 Processor Exceptions Handlers                         */
/******************************************************************************/
/* HC-SR04 Echo 接在 EXTI14，STM32F1 将 EXTI10~15 共用一个向量。 */
void EXTI15_10_IRQHandler(void)  /* 接口用途：响应EXTI15硬件中断。 */
{
  ultrasonic_echo_exti_handler();  /* 记录回波边沿并换算距离。 */
}

/**
  * @}
  */ 


/******************* (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
