/**
 ******************************************************************************
 * @file    at8236.h
 * @brief   松甲 四路 AT8236 编码器电机驱动板（四轮）驱动
 *           通过 USART1 文本命令控制（115200，$ 开头 ! 结尾）。
 *           板子自带闭环调速：发 $Car:a,b,c,d! 设定速度（-1~1）即可，
 *           编码器由板子读取，STM32 可选读回累计计数用于里程统计。
 *
 * 
 ******************************************************************************
 */
#ifndef __AT8236_H  /* 未定义此宏时才编译下文。 */
#define __AT8236_H  /* 标记本头文件已展开或启用该编译选项。 */

/* 速度参数用千分之一作单位，例如 left=130 表示左侧目标为 +0.130。上层统一规定正数向前；实际电机的通道顺序和安装方向由驱动层转换。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

/* 初始化 USART1，并发送电机类型、轮径和编码器参数。 */
void     at8236_init(void);  /* 接口用途：初始化电机串口、DMA和反馈中断。 */
/* left/right：左右两侧四个电机目标速度，统一使用 $Car 闭环命令。 */
/* 车身坐标里正数代表向前。
 * 左右目标各自复制给同侧前后轮，驱动层再按各电机方向符号映射到 A/B/C/D。 */
void     at8236_set_speed_all(int16_t left, int16_t right);  /* 接口用途：向四轮下发同侧相同的闭环目标。 */
void     at8236_set_axles(int16_t left, int16_t right, int16_t rear_left, int16_t rear_right);  /* 接口用途：按实际通道和安装方向排列四轮命令。 */
/* left/right：只给前左、前右发送开环 PWM，后轮通道保持 0。 */
void     at8236_set_pwm_front(int16_t left, int16_t right);  /* 接口用途：操作电机驱动板 at8236_set_pwm_front。 */
/* ch：通道编号；返回最近一次读回的累计编码器计数。 */
int32_t  at8236_encoder_total(int ch);  /* 接口用途：读取最近一帧累计轮脉冲。 */
uint32_t at8236_encoder_frame(void); /* 每收到一帧完整有效的累计计数才递增 */
/* ch：通道编号；返回最近一次 20 ms 编码器计数。 */
int32_t  at8236_encoder_20ms(int ch);  /* 接口用途：操作电机驱动板 at8236_encoder_20ms。 */
/* 请求四个通道的累计编码器值。 */
uint8_t  at8236_tx_ready(void);  /* 接口用途：操作电机驱动板 at8236_tx_ready。 */
void     at8236_read_encoder(void);  /* 接口用途：向驱动板请求四轮累计计数。 */
uint32_t at8236_rx_bytes(void);  /* 接口用途：操作电机驱动板 at8236_rx_bytes。 */
uint32_t at8236_rx_errors(void);  /* 接口用途：操作电机驱动板 at8236_rx_errors。 */
uint32_t at8236_requests(void);  /* 接口用途：操作电机驱动板 at8236_requests。 */
const char *at8236_last_reply(void);  /* 接口用途：操作电机驱动板 at8236_last_reply。 */
/* 请求四个通道最近 20 ms 的编码器计数。 */
void     at8236_read_encoder_20ms(void);  /* 接口用途：操作电机驱动板 at8236_read_encoder_20ms。 */
/* 主循环反复调用，解析 USART1 接收中断收集的完整返回帧。 */
void     at8236_poll(void);  /* 接口用途：解析已收齐的驱动板数据帧。 */

#endif /* __AT8236_H */
