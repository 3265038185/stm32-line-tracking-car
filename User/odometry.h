/**
 ******************************************************************************
 * @file    odometry.h
 * @brief   里程计 —— 时间 / 路程统计
 *           - 时间：SysTick 控制周期累加；
 *           - 左前轮行程提供路线控制依据，左右轮平均行程估计本趟车身中心路程。
 *           编码器计数为 32 位累计值（板子维护），增量用 32 位差分，无回绕问题。
 *
 * 换算使用 car_config.h 中的轮径和每转计数。
 ******************************************************************************
 */
#ifndef __ODOMETRY_H  /* 未定义此宏时才编译下文。 */
#define __ODOMETRY_H  /* 标记本头文件已展开或启用该编译选项。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

typedef struct {  /* 为一组相关字段或取值定义类型。 */
    uint32_t time_ms;               /* 累计时间 ms */
    uint32_t distance_mm;           /* 旧的左前轮行程，保留给路线控制，单位 mm。 */
    uint32_t enc_last;              /* 上次前轮编码器累计计数（32 位） */
    uint32_t enc_abs_accum;         /* 累计 |脉冲增量| */
    /* 下列字段只影响终点成绩，不改变路线状态机的任何门槛。 */
    uint32_t trip_l, trip_r;       /* 上一帧左右前轮的累计编码器值。 */
    uint32_t trip_twice;           /* 车身中心行程的两倍，单位为脉冲，最后统一换算。 */
    uint8_t trip_ready;            /* 首帧只记起点，避免上次运行的累计值混入。 */
    uint8_t trip_invalid;          /* 编码器跳变时停止报告不可信的成绩。 */
} odom_t;

#define ODOM_TRIP_UNKNOWN 0xffffffffu /* 只传递给成绩显示，不能用作路线行程。 */

/* 仅收到一帧新累计数时调用。forward_l/r 是前进时各自编码器的符号。
 * running 表示本趟已经发车；opposite 表示两侧轮令方向相反。 */
void odom_trip_sample(odom_t *o, uint32_t left, uint32_t right, int8_t forward_l,
                      int8_t forward_r, uint8_t running, uint8_t opposite);
uint32_t odom_trip_mm(const odom_t *o); /* 终点时将累计脉冲四舍五入换算为毫米。 */

/* o：里程计对象；清零时间、距离、编码器基准。 */
void     odom_reset(odom_t *o);  /* 接口用途：重置里程与计时。 */
/* o：里程计对象；每个控制周期调用一次，时间增加 10 ms。 */
void     odom_tick(odom_t *o);  /* 接口用途：将累计时间增加一个控制周期。 */
/* o：里程计对象；enc_total：AT8236 返回的累计编码器计数。 */
/* enc_total 是驱动板回传的累计数。
 * 相邻两次调用的差值才是新走过的脉冲，不能每拍都把总数加到里程上。 */
void     odom_update(odom_t *o, int32_t enc_total);  /* 接口用途：把新增编码器脉冲换算为里程。 */

#endif /* __ODOMETRY_H */
