/**
 ******************************************************************************
 * @file    odometry.h
 * @brief   里程计 —— 时间 / 路程统计
 *           - 时间：SysTick 控制周期累加；
 *           - 路程：AT8236 板读回的前轮编码器累计计数 × 轮周 / 每转脉冲。
 *           编码器计数为 32 位累计值（板子维护），增量用 32 位差分，无回绕问题。
 *
 * 换算使用 car_config.h 中的轮径和每转计数。
 ******************************************************************************
 */
#ifndef __ODOMETRY_H
#define __ODOMETRY_H

#include "stm32f10x.h"

typedef struct {
    uint32_t time_ms;               /* 累计时间 ms */
    uint32_t distance_mm;           /* 累计路程 mm */
    uint32_t enc_last;              /* 上次前轮编码器累计计数（32 位） */
    uint32_t enc_abs_accum;         /* 累计 |脉冲增量| */
} odom_t;

/* o：里程计对象；清零时间、距离、编码器基准。 */
void     odom_reset(odom_t *o);
/* o：里程计对象；每个控制周期调用一次，时间增加 10 ms。 */
void     odom_tick(odom_t *o);
/* o：里程计对象；enc_total：AT8236 返回的累计编码器计数。 */
/* enc_total 是驱动板回传的累计数。
 * 相邻两次调用的差值才是新走过的脉冲，不能每拍都把总数加到里程上。 */
void     odom_update(odom_t *o, int32_t enc_total);

#endif /* __ODOMETRY_H */
