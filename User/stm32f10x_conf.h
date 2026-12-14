/**
 ******************************************************************************
 * @file    stm32f10x_conf.h
 * @brief   STM32F10x 标准外设库 外设裁剪头（本项目所需外设）
 *           配合宏 USE_STDPERIPH_DRIVER 使用；仅包含本项目用到的外设，
 *           减少编译时间。放到 Keil 工程包含路径（与 SPL inc/ 同级或工程根）。
 ******************************************************************************
 */
#ifndef __STM32F10x_CONF_H  /* 未定义此宏时才编译下文。 */
#define __STM32F10x_CONF_H  /* 标记本头文件已展开或启用该编译选项。 */

/* 本项目使用的外设（按需取消注释；未列出的外设不包含） */
#include "stm32f10x_gpio.h"  /* 引入stm32f10x_gpio.h中的接口与类型。 */
#include "stm32f10x_rcc.h"  /* 引入stm32f10x_rcc.h中的接口与类型。 */
#include "stm32f10x_tim.h"  /* 引入stm32f10x_tim.h中的接口与类型。 */
#include "stm32f10x_exti.h"  /* 引入stm32f10x_exti.h中的接口与类型。 */
#include "stm32f10x_usart.h"  /* 引入stm32f10x_usart.h中的接口与类型。 */
#include "stm32f10x_i2c.h"  /* 引入stm32f10x_i2c.h中的接口与类型。 */
#include "misc.h"          /* NVIC */

/* assert_param 宏：SPL 库内部大量使用，缺失会导致"隐式声明"警告与链接错误 */
#ifdef  USE_FULL_ASSERT  /* 仅在此宏已定义时编译。 */
  #define assert_param(expr) ((expr) ? (void)0 : assert_failed((uint8_t *)__FILE__, __LINE__))  /* 定义编译期常量或宏 assert_param(expr。 */
  void assert_failed(uint8_t* file, uint32_t line);  /* 接口用途：调用 assert_failed。 */
#else  /* 编译另一种配置。 */
  #define assert_param(expr) ((void)0)  /* 定义编译期常量或宏 assert_param(expr。 */
#endif /* USE_FULL_ASSERT */

#endif /* __STM32F10x_CONF_H */
