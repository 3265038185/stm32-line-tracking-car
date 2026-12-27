/**
 ******************************************************************************
 * @file    odometry.c
 * @brief   里程计：路线用的左前轮行程与终点用的车身中心路程。
 *           编码器计数来自 AT8236 板读回的 32 位累计值，增量用 32 位差分，
 *           无 16 位回绕问题。轮径/每转计数为占位值，待实测标定。
 ******************************************************************************
 */
/* 初学者导读
 * distance_mm 仍供分叉和环岛判断。终点另算车身中心的路程，减少原地转向造成的虚增。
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
    o->trip_l = o->trip_r = 0u;  /* 本趟还没有起始编码器值。 */
    o->trip_twice = 0u;          /* 历次路程不带入本趟。 */
    o->trip_ready = o->trip_invalid = 0u;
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

/* 差速底盘每一小段的中心路程是 |左轮有向位移 + 右轮有向位移| / 2。
 * 两轮同向时相加，反向时相减。原地转一圈、两侧轮程相等，中心路程约为零。
 * 每帧先取绝对值再累加，倒车不会抵消前面已经走过的路。 */
void odom_trip_sample(odom_t *o, uint32_t left, uint32_t right, int8_t forward_l,
                      int8_t forward_r, uint8_t running, uint8_t opposite)
{
    uint32_t dl = left - o->trip_l;   /* 无符号差允许编码器从 0xffffffff 回到 0。 */
    uint32_t dr = right - o->trip_r;
    uint32_t step;
    o->trip_l = left;
    o->trip_r = right;
    if (!o->trip_ready || !running) {
        o->trip_ready = 1u;           /* 发车前继续跟踪基准，抬车转轮不计入本趟。 */
        return;
    }
    /* 电机镜像安装时，一个编码器正计、另一个负计也可能都是前进。
     * 已知两侧前进符号就核对实际方向。只报绝对值的板子可由反向轮令识别原地转向。 */
    if (forward_l && forward_r &&
        (((dl ^ dr) >> 31) != (uint32_t)(forward_l != forward_r))) opposite = 1u;
    if (dl > 0x7fffffffu) dl = 0u - dl;
    if (dr > 0x7fffffffu) dr = 0u - dr;
    /* 与避障模块采用相同的十圈跳变门槛。异常帧不应让屏幕凭空多出数百米。 */
    if (dl > 10u * ENCODER_COUNTS_PER_WHEEL_REV || dr > 10u * ENCODER_COUNTS_PER_WHEEL_REV) {
        o->trip_invalid = 1u;
        return;
    }
    step = opposite ? (dl > dr ? dl - dr : dr - dl) : dl + dr;
    if (step > 0xffffffffu - o->trip_twice) o->trip_invalid = 1u;
    else o->trip_twice += step;        /* 不按帧取整，保留低速时不足一毫米的轮程。 */
}

uint32_t odom_trip_mm(const odom_t *o)
{
    if (!o->trip_ready || o->trip_invalid) return ODOM_TRIP_UNKNOWN;
    return (uint32_t)(((uint64_t)o->trip_twice * WHEEL_CIRCUMFERENCE_MM_Q +
                       ENCODER_COUNTS_PER_WHEEL_REV) / (2u * ENCODER_COUNTS_PER_WHEEL_REV));
}
