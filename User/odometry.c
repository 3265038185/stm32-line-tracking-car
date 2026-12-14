/**
 ******************************************************************************
 * @file    odometry.c
 * @brief   里程计：时间与左前轮累计路程统计。
 *           编码器计数来自 AT8236 板读回的 32 位累计值，增量用 32 位差分，
 *           无 16 位回绕问题。轮径/每转计数为占位值，待实测标定。
 ******************************************************************************
 */
/* 初学者导读
 * 本模块累计前左轮走过的轮缘距离。负向计数也会增加累计行程，因此转弯、打滑时 distance_mm 与车身中心的前进距离会不同。终点距离和环内距离门槛均应结合这一点解释。
 */
#include "odometry.h"
#include "car_config.h"

/*
 * 【里程计算基础】当前累计脉冲减上次累计脉冲得到本周期新增脉冲；
 * 新增脉冲乘轮周再除以每圈脉冲数，就得到本周期移动距离；
 * 本文件只做换算，不直接控制电机。
 */

/*
 * 初学者知识：编码器给的是“脉冲数”，不是毫米。
 * 先用本次累计值减上次累计值，得到这一个控制周期走过的脉冲数；
 * 再用轮周 / 每圈脉冲数，把脉冲换算成毫米。
 * 这里使用 uint64_t 做中间乘法，避免 32 位乘法先溢出。
 */

void odom_reset(odom_t *o)
{
    o->time_ms       = 0;
    o->distance_mm   = 0;
    o->enc_last      = 0;
    o->enc_abs_accum = 0;
}

void odom_tick(odom_t *o)
{
    /* 该函数每 10 ms 调用一次，所以时间只增加控制周期。 */
    o->time_ms += CONTROL_PERIOD_MS;
}

void odom_update(odom_t *o, int32_t enc_total)
{
    /* 累计计数差分：delta 表示本周期新增的编码器脉冲。 */
    /* 用无符号数做减法，计数跨越32位边界时也能得到正确的小增量。
     * 假设两次采样相差不到半个计数范围。倒车也累计轮缘走过的路程。 */
    uint32_t current = (uint32_t)enc_total;
    uint32_t delta = current - o->enc_last;
    o->enc_last = current;
    if (delta > 0x7fffffffu) delta = 0u - delta;
    o->enc_abs_accum += (uint32_t)delta;

    /* 例如计数增加一整圈，distance_mm 就累计一个轮周。
     * 这里使用前左轮累计行程，倒车和原地转向也可能让读数增加，因此它表示轮子走过的距离。 */
    o->distance_mm = (uint32_t)((uint64_t)o->enc_abs_accum *
                                 WHEEL_CIRCUMFERENCE_MM_Q /
                                 ENCODER_COUNTS_PER_WHEEL_REV);
}
