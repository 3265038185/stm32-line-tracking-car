#ifndef CAR_PACE_H
#define CAR_PACE_H

#include <stdint.h>

/*
 * main.c 选择路线后，pace_bend 只在运动反馈有效的窄线段修正差速。
 * 随后 pace_drive 给两侧同乘一个系数，在提速时保留轮速比。
 * 倍率用 Q8 表示，256 代表原速，512 代表两倍指令。
 */
typedef enum {
    PACE_STANDARD,       /* 无可靠线形、故障、停车定位等情况，直接沿用原轮令。 */
    PACE_STRAIGHT,       /* 起步直道，前中排方向一致时允许测定车速。 */
    PACE_PASS,           /* 确认直穿第一个十字时保持来速，不学习宽线。 */
    PACE_CONNECTOR,      /* 出环后的短直道，与起步直道共用限速。 */
    PACE_BEND,           /* 单条线上的普通纠偏和返程。 */
    PACE_RING,           /* 下环稳定跟弧，未接近切点或分叉。 */
    PACE_SMALL_LOOP,     /* 左上小圈，保持两侧指令的几何比例。 */
    PACE_APPROACH,       /* 新回波提示即将接近障碍物，预留减速距离。 */
    PACE_GUARD,          /* 切点、路口、慢行接近障碍和回线交接。 */
    PACE_AVOID,          /* 只补偿实测明显偏慢的底盘，受避障独立上限保护。 */
    PACE_RING_LEAD,      /* 接近切点但尚未见到后方分叉，平顺降至分叉通过速度。 */
    PACE_RING_GAP,       /* 稳定圆弧短暂全白，沿用现有倍率，保留原有丢线计时。 */
    PACE_GAP_APPROACH,   /* 障碍前已经确认断线，按实际车速承接低速靠近。 */
    PACE_LINE_GAP,       /* 有窄线记忆的普通路段，短时全白时允许短暂保持原倍率。 */
    PACE_GAP             /* 短暂探头空白时禁止继续增加倍率。 */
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
    uint8_t learning;             /* 0 未采集，1 等待轮速稳定，2 测距中。 */
    uint8_t valid_motion;         /* 新帧中至少一个车轮有实际进展。 */
    uint8_t steady;               /* 上一拍有无足够稳定的直线证据。 */
    uint16_t stale_events;        /* 运动中编码器回包超时的次数，同一次断帧仅计一次。 */
    uint8_t fade_ticks;           /* 回包接近超时，按剩余拍数撤回额外提速，0表示无需过渡。 */
    uint8_t gap_ticks;            /* 记录连续看不到线的拍数。 */
    uint8_t edge_ticks, edge_mask;  /* 仅对持续压住同一外沿的情形允许转入原来的急转。 */
    uint16_t road_limit;  /* 单拍路段限速，零表示采用原有分区。 */
    uint8_t trim_ticks;   /* 内侧探头连续偏移时长，防止小抖动触发大转向。 */
    uint8_t started;              /* 只有第一次给出非零轮令时启动计时。 */
    uint32_t start_tick;          /* 从发车开始的基准拍，包含避障等待和漏拍。 */
} pace_t;

void pace_bend(pace_t *p, uint8_t mask, uint8_t ring, int16_t old_l, int16_t old_r, int16_t *left, int16_t *right);
void pace_sample(pace_t *p, uint32_t now, uint32_t frame, uint32_t fl, uint32_t fr);
void pace_drive(pace_t *p, uint32_t now, pace_mode_t mode, int16_t left, int16_t right);
uint32_t pace_elapsed_ms(const pace_t *p, uint32_t now);
#endif
