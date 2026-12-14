/**
 ******************************************************************************
 * @file    stm32f10x_conf.h
 * @brief   STM32F10x 标准外设库 外设裁剪头（本项目所需外设）
 *           配合宏 USE_STDPERIPH_DRIVER 使用；仅包含本项目用到的外设，
 *           减少编译时间。放到 Keil 工程包含路径（与 SPL inc/ 同级或工程根）。
 ******************************************************************************
 */
#ifndef __STM32F10x_CONF_H
#define __STM32F10x_CONF_H

/* 本项目使用的外设（按需取消注释；未列出的外设不包含） */
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"
#include "stm32f10x_exti.h"
#include "stm32f10x_usart.h"
#include "stm32f10x_i2c.h"
#include "misc.h"          /* NVIC */

/* assert_param 宏：SPL 库内部大量使用，缺失会导致"隐式声明"警告与链接错误 */
#ifdef  USE_FULL_ASSERT
  #define assert_param(expr) ((expr) ? (void)0 : assert_failed((uint8_t *)__FILE__, __LINE__))
  void assert_failed(uint8_t* file, uint32_t line);
#else
  #define assert_param(expr) ((void)0)
#endif /* USE_FULL_ASSERT */

#endif /* __STM32F10x_CONF_H */
