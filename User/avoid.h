#ifndef __AVOID_H  /* 未定义此宏时才编译下文。 */
#define __AVOID_H  /* 标记本头文件已展开或启用该编译选项。 */
/* 从 avoid_step 的返回值理解控制权：返回 1 时，即使写入的左右目标都是零，本拍也必须执行避障的指令。停车等待第二次回波就是这种情况。 */

#include "sensor.h"  /* 引入sensor.h中的接口与类型。 */

/* 从原路线左侧绕行。起绕角由测距和几何尺寸计算，回切时还会用前排确认原线。 */
/* 每个名称是一个整数状态，SONAR 输出的 STATE 就是它的编号。
 * 正常 0，等待第二次测距 1，左转 2，向左绕开 3，转回平行 4，越过障碍 5，转向原线 6，横向返回 7，回正 8，寻原线 9，故障 10，断线接近 11。 */
#define AVOID_GAP_GUARD 2u /* 仅短缝重获线时沿用过渡纠偏。正常绕障回线只防重复触发。 */

typedef enum {  /* 为一组相关字段或取值定义类型。 */
    AVOID_NORMAL, AVOID_CONFIRM, AVOID_LEFT, AVOID_OFFSET, AVOID_PARALLEL,
    AVOID_BYPASS, AVOID_INWARD, AVOID_BACK, AVOID_ALIGN, AVOID_SEEK, AVOID_FAILED,
    AVOID_GAP_APPROACH
} avoid_state_t;

typedef enum { REJOIN_FIND, REJOIN_ALIGN, REJOIN_VERIFY } rejoin_state_t;  /* 为一组相关字段或取值定义类型。 */
typedef struct {  /* 为一组相关字段或取值定义类型。 */
    avoid_state_t state;  /* 声明运行阶段。 */
    avoid_state_t failed_stage;   /* 停车前正在执行的阶段 */
    uint32_t diagnostic_age_ms;  /* 声明diagnostic_age_ms。 */
    uint8_t diagnostic_front;  /* 声明diagnostic_front。 */
    const char *failure;         /* OLED与串口共用的锁存原因 */
    /* entered 统计本段总用时，progressed 记录最近一次两轮都取得进展的时刻。
     * start_l/r 是脉冲起点；
     * ahead_tick 是前方测距记录的节拍。 */
    uint32_t entered, progressed, start_l, start_r, ahead_tick;  /* 声明entered、progressed、起点左、起点右、ahead_tick。 */
    uint8_t settling; /* 换向后短暂停轮，等累计编码器给出下一段的起点。 */
    /* 左右前轮独立记录最近实际移动的时刻和脉冲位置。 */
    uint32_t moved_l, moved_r, mark_l, mark_r;  /* 声明moved_l、moved_r、mark_l、mark_r。 */
    int16_t last_l, last_r; /* 上一拍连续运动的目标，停车后不再沿用。 */
    uint8_t watched; /* 上一拍有有效驱动命令的侧：bit0 左、bit1 右 */
    uint32_t gap_started; /* 首次离开原线的节拍，暂停测距确认时继续累计 */
    uint8_t brake_confirm; /* 首次回波过近，等待确认期间保持停车 */
    float leg_angle; /* 本次斜出和斜回的共同目标角，弧度 */
    uint16_t completed;  /* 声明completed。 */
    uint32_t encoder_frame, encoder_tick; /* 最近一次收到累计编码器帧的节拍 */
    uint8_t jump_frames; /* Consecutive rejected total-count frames. */
    uint32_t jump_l, jump_r; /* 异常帧原值，停车后冻结 */
    uint32_t stage_requests, stage_frames, stage_bytes, stage_errors;  /* 声明stage_requests、stage_frames、stage_bytes、stage_errors。 */
    /* centered 累计断线接近的确认拍数；
     * ahead 记住近期前方出现过有效目标。 */
    uint8_t centered, ahead;  /* 声明居中确认、ahead。 */
    /* pose_l/r 是计算姿态时的上一对编码器读数；
     * last_seen_mm 记录上次前排见线的位置，verified_mm 和 paired_mm 分别累计前排、前中两排共同确认的行程。 */
    uint32_t pose_l, pose_r, last_seen_mm, verified_mm, paired_mm;  /* 声明pose_l、pose_r、上次已检测标志毫米、持续跟线确认距离、paired_mm。 */
    float coast_r_mm;  /* S4由前进换到右转时，右轮还在正转的待核实距离。 */
    float lateral_mm, heading_rad; /* 以入段直线为零，向左为正；只在避障期间积分 */
    /* 编码器行程先取绝对值，sign_l/r 用上一拍轮令的方向补回正负号。
     * 这样左、右轮反转时也能估计朝向。 */
    int8_t forward_l, forward_r;  /* 直行时每个编码器计数变化的符号，0 代表未知。 */
    uint8_t signed_feedback;  /* 位0、位1分别表示左、右编码器已验证反转时符号也会反转。 */
    int8_t sign_l, sign_r;  /* 声明方向符号左、方向符号右。 */
    /* verifying 表示正在核对候选原线，verify_blank 标记中间漏看过线，confirm_from_gap 用于在近回波消失后回到正确的接近阶段。 */
    uint8_t verifying, verify_blank, confirm_from_gap;  /* 声明verifying、verify_blank、断线上接近障碍标志。 */
    uint32_t return_extra_started;  /* 声明return_extra_started。 */
    uint8_t side_clear;  /* 声明侧向离开确认。 */
    uint8_t bypass_braked;     /* 回正后首次近回波先停车复测 */
    uint32_t bypass_brake_tick;  /* 声明bypass_brake_tick。 */
    uint8_t return_extra_active;  /* 声明return_extra_active。 */
    uint32_t handoff_tick;  /* 声明交接时刻。 */
    uint8_t handoff_guard, acquire_missing;  /* 声明交还循迹保护期、acquire_missing。 */
    rejoin_state_t rejoin;  /* 声明重新接线子状态。 */
    int16_t seen_error;  /* 声明已检测标志误差。 */
    float seen_heading;  /* 声明已检测标志航向。 */
    uint32_t forward_counts;  /* 声明确认期间的前进脉冲。 */
    uint8_t limit_check, limit_center_ticks; /* S7到达行程上限后的停车复核 */
    uint32_t limit_tick;  /* 声明上限时刻。 */
    uint32_t line_seen_tick;  /* 声明黑线已检测标志时刻。 */
    uint8_t saw_candidate;  /* 声明saw_candidate。 */
    uint32_t return_echo_tick;  /* 声明回线回波时刻。 */
    uint8_t return_near;  /* 声明回线近障。 */
    uint32_t sweep_line_tick;  /* S7先见右侧窄线的时刻，与舵机侧扫相互独立。 */
    uint8_t sweep_line_phase;  /* 0未开始，1右侧先见线，3中央与右二，2已扫过中央待左侧复核。 */
    uint8_t back_center_seen;  /* 只记 S7 本次扫过中央，不表示车身已经回正。 */
    uint8_t stripe_state; /* 0未见，1正经过，2单条窄线，3宽区或多条 */
    uint16_t drive_gain; /* 直行标定系数 G，用于接线轮速补偿。 */
    uint8_t bypass_reached; /* 达到直行目标后保持停轮，防止等扫描时重新起步。 */
    uint32_t last_center_tick; /* S9 最近一次可信中央窄线的节拍，侧路不刷新。 */
    uint8_t clear_scans; /* S5 连续完整右扫净空次数，最多两次。 */
    int16_t side_cm;             /* 本次侧向测距值，-1 表示当前没有新的测量。 */
    /* 侧向扫程结果：-1 为无效，0 为已测但无回波，正值为距离（厘米）。 */
    uint8_t sweep_cycle_done;  /* 声明sweep_cycle_done。 */
    int16_t sweep_cycle_min_cm;  /* 声明sweep_cycle_min_cm。 */
} avoid_t;

void avoid_init(avoid_t *a);  /* 接口用途：清空绕障状态并标记距离未知。 */
/* S6原地右转时角度变化快，不能在无反馈时一直维持转向命令。 */
#define INWARD_PAUSE_MS 250u  /* 定义编译期常量或宏 INWARD_PAUSE_MS。 */
#define ENCODER_RETRY_LIMIT_MS 4000u  /* 定义编译期常量或宏 ENCODER_RETRY_LIMIT_MS。 */
uint8_t avoid_can_wait_encoder(avoid_state_t state);  /* 接口用途：检查当前阶段能否等待反馈。 */
/* echo: -1=本拍没有新结果，0=本次无回波，正数=厘米。
 * 返回1表示本拍由避障直接给出左右轮目标，含零速停车。 */
uint8_t avoid_step(avoid_t *a, uint32_t now, int16_t echo, uint8_t eligible,
                   const sensor_t *s, int16_t *left, int16_t *right);  /* 接口用途：决定避障是否接管左右轮。 */
#endif  /* 结束条件编译范围。 */
