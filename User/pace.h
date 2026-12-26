#ifndef CAR_PACE_H
#define CAR_PACE_H

#include <stdint.h>

/* 路线模块决定走哪条线，配速模块只限制实际发送给驱动板的命令。
 * 普通直线、圆环、交叉小圈都用同一个前进量上限。切换路线不切换倍率。 */
typedef enum {
    PACE_STANDARD,  /* 零速、故障、测距复核等直接服从原控制量。 */
    PACE_STRAIGHT,  /* 稳定直行时允许学习G，输出上限与普通循迹一致。 */
    PACE_FOLLOW,    /* 普通循迹、路口和弯道，保留两侧原有速度比。 */
    PACE_GAP,       /* 丢线时服从寻线减速，不靠惯性恢复车速。 */
    PACE_AVOID      /* 避障动作有独立的起步斜坡及有限的低速补偿。 */
} pace_mode_t;

typedef struct {
    int16_t left, right;          /* 实际输出到 AT8236 的指令，仍以车头向前为正。 */
    uint16_t scale_q8;            /* 本拍真正采用的共同倍率。 */
    uint16_t gain_milli;          /* 单位指令对应的 mm/s 乘以 1000，0 代表尚未测准。 */
    uint32_t frame, sample_tick;  /* 最近收到的累计编码器帧和时刻。 */
    uint32_t prev_l, prev_r;      /* 两个前轮上次的计数，按无符号数处理回绕。 */
    uint32_t learn_tick;          /* 匀速标定窗口的起点，单位为控制拍。 */
    uint32_t learn_l, learn_r;    /* 对应起点的两个轮计数。 */
    uint16_t learn_cmd;           /* 采样期间的平均轮令参考值。 */
    int8_t forward_l, forward_r;   /* 各轮前进时累计计数可能增加也可能减少，由匀速窗口学习。 */
    int8_t vote_l, vote_r;        /* 两次直行回包符号一致才能确认正走方向，不要求已经算出轮速增益。 */
    uint16_t candidate_gain;     /* 本轮较低的增益测量，用于比对三个连续窗口。 */
    uint8_t learning;             /* 0 未采集，1 等稳定，2 测距中，3/4 为一次/两次低增益证据。 */
    uint8_t valid_motion;         /* 新帧中至少一个车轮有实际进展。 */
    uint8_t steady;               /* 上一拍有无足够稳定的直线证据。 */
    uint8_t launch_line;          /* 发车直道允许首次标定和等速起步取整补偿，不影响路线选择。 */
    uint8_t launch_gap;           /* 发车直道暂时漏线，已在前进时不继续抬高均速。 */
    uint8_t steer_step;           /* 本拍半差速调整步长。0 表示直接使用原控制量。 */
    uint8_t approach_cm;          /* 本拍正前方障碍距离，0表示不启用接近限速。 */
    uint16_t stale_events;        /* 运动中编码器回包超时的次数，同一次断帧仅计一次。 */
    uint8_t edge_ticks, edge_mask;  /* 仅对持续压住同一外沿的情形允许转入原来的急转。 */
    uint16_t road_limit;  /* 单拍路段限速，零表示采用统一低速上限。 */
    uint8_t trim_ticks;   /* 内侧探头连续偏移时长，防止小抖动触发大转向。 */
    uint8_t started;              /* 只有第一次给出非零轮令时启动计时。 */
    uint32_t start_tick;          /* 从发车开始的基准拍，包含避障等待和漏拍。 */
    uint32_t first_gain_ms;       /* 首次可信G距发车多少毫秒。停车后查 MOTION，0 表示从未标定成功。 */
} pace_t;

void pace_bend(pace_t *p, uint8_t mask, uint8_t ring, int16_t old_l, int16_t old_r, int16_t *left, int16_t *right);
void pace_sample(pace_t *p, uint32_t now, uint32_t frame, uint32_t fl, uint32_t fr);
void pace_drive(pace_t *p, uint32_t now, pace_mode_t mode, int16_t left, int16_t right);
uint32_t pace_elapsed_ms(const pace_t *p, uint32_t now);
#endif
