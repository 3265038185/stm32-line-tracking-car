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
#include "odometry.h"  /* 引入odometry.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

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

void odom_reset(odom_t *o)  /* 接口用途：重置里程与计时。 */
{
    o->time_ms       = 0;  /* 清零或复位时间毫秒。 */
    o->distance_mm   = 0;  /* 清零或复位距离毫米。 */
    o->enc_last      = 0;  /* 清零或复位o->enc_last。 */
    o->enc_abs_accum = 0;  /* 清零或复位o->enc_abs_accum。 */
}

void odom_tick(odom_t *o)  /* 接口用途：将累计时间增加一个控制周期。 */
{
    /* 该函数每 10 ms 调用一次，所以时间只增加控制周期。 */
    o->time_ms += CONTROL_PERIOD_MS;  /* 时间毫秒累加右侧增量。 */
}

void odom_update(odom_t *o, int32_t enc_total)  /* 接口用途：把新增编码器脉冲换算为里程。 */
{
    /* 累计计数差分：delta 表示本周期新增的编码器脉冲。 */
    /* 用无符号数做减法，计数跨越32位边界时也能得到正确的小增量。
     * 假设两次采样相差不到半个计数范围。倒车也累计轮缘走过的路程。 */
    uint32_t current = (uint32_t)enc_total;  /* 计算并保存当前。 */
    uint32_t delta = current - o->enc_last;  /* 计算并保存delta。 */
    o->enc_last = current;  /* 设置o->enc_last，取值为当前。 */
    if (delta > 0x7fffffffu) delta = 0u - delta;  /* delta超过0x7fffffffu时，计算并保存delta。 */
    o->enc_abs_accum += (uint32_t)delta;  /* o->enc_abs_accum累加右侧增量。 */

    /* 例如计数增加一整圈，distance_mm 就累计一个轮周。
     * 这里使用前左轮累计行程，倒车和原地转向也可能让读数增加，因此它表示轮子走过的距离。 */
    o->distance_mm = (uint32_t)((uint64_t)o->enc_abs_accum *
                                 WHEEL_CIRCUMFERENCE_MM_Q /
                                 ENCODER_COUNTS_PER_WHEEL_REV);  /* 计算并保存距离毫米。 */
}
