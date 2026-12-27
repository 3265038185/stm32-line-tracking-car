/* 四个普通橡胶轮：向左平移一条车宽需要先转向，再向前走。
 * 分段重取编码器起点。回正和右转采用原地差速，直行单独执行。 */
/* 初学者导读
 * 进入一个阶段时，enter 建立新的计时和编码器参考点。跟踪故障应从 failed_stage 开始，再看本阶段的回波、左右轮增量与前排位图。左转角按两轮行程差估算；舵机角度只说明探头指向。
 */
#include "avoid.h"  /* 引入avoid.h中的接口与类型。 */
#include "at8236.h"  /* 引入at8236.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */
#include "ultrasonic.h"  /* 引入ultrasonic.h中的接口与类型。 */
#include <string.h>  /* 引入string.h中的接口与类型。 */
#include <math.h>  /* 引入math.h中的接口与类型。 */

/* 左绕可采用较小角度，但右转仍保留原有的最小角度，再由调用点叠加约 7°。 */
static float inward_leg(const avoid_t *a)
{
    return fmaxf(a->leg_angle, AVOID_LEG_MIN_RAD);
}

/* a 指向这辆车的避障记录。
 * 清零后枚举值 0 对应 AVOID_NORMAL，即正常循迹、等待障碍。 */
uint8_t avoid_can_wait_encoder(avoid_state_t state)  /* 接口用途：检查当前阶段能否等待反馈。 */
{
    return state == AVOID_LEFT || state == AVOID_OFFSET ||
           state == AVOID_PARALLEL || state == AVOID_BYPASS || state == AVOID_INWARD;  /* 返回当前阶段是否允许等待编码器。 */
}

void avoid_init(avoid_t *a)  /* 接口用途：清空绕障状态并标记距离未知。 */
{
    memset(a, 0, sizeof(*a));  /* 逐字节填充指定内存。 */
    a->side_cm = -1;  /* 计算并保存侧向厘米。 */
    a->sweep_cycle_min_cm = -1;  /* 计算并保存a->sweep_cycle_min_cm。 */
    a->leg_angle=AVOID_LEG_MAX_RAD;  /* 设置绕障斜行角度，取值为AVOID_LEG_MAX_RAD。 */
}

/* 进入一个新动作。
 * next 是下一阶段，now 是当前节拍。
 * 把本段的计时和进展记录重新起算，completed 等整趟数据继续保留。 */
static void enter(avoid_t *a, avoid_state_t next, uint32_t now)  /* 接口用途：切换避障阶段，同时重置该段计时和里程基准。 */
{
    /* S3结束后仍向左前行，S4只增加航向修正，可以沿用当前运动方向。 */
    a->settling = next >= AVOID_LEFT && next <= AVOID_SEEK &&
                  !(a->state == AVOID_OFFSET && next == AVOID_PARALLEL);  /* 计算并保存a->settling。 */
    if (next >= AVOID_LEFT && next <= AVOID_SEEK) {  /* 所列条件同时成立时。 */
        a->start_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);  /* 计算并保存起点左。 */
        a->start_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);  /* 计算并保存起点右。 */
    }
    a->sweep_line_phase = 0;  /* 不跨避障阶段拼接两段黑线。 */
    a->back_right_ticks = 0;
    a->coast_r_mm = 0.0f;  /* 不把换向前的惯性带入下一阶段。 */
    a->state = next;  /* 设置运行阶段，取值为下一避障阶段。 */
#if SERVO_ENABLE && SERVO_AVOID_LOOK_ENABLE  /* 编译时选择对应实现。 */
    /* 左前绕出与旁通阶段连续向右扫，其余阶段回正前。 */
    if (next == AVOID_PARALLEL || next == AVOID_BYPASS)  /* 任一条件成立时。 */
        servo_sweep_begin(now);  /* 启动右侧扫描。 */
    else  /* 前面分支未命中。 */
        servo_sweep_stop(now);  /* 停止侧扫并让探头回正。 */
#endif  /* 结束条件编译范围。 */
    if (next == AVOID_PARALLEL) {  /* 下一避障阶段等于回正时。 */
        a->side_clear = 0;  /* 清零或复位侧向离开确认。 */
    }
    a->entered = a->progressed = now;  /* 计算并保存a->entered。 */
    a->limit_check=a->limit_center_ticks=0;  /* 计算并保存上限复核标志。 */
    a->jump_frames = 0;  /* 清零或复位a->jump_frames。 */
    a->watched = 0;  /* 清零或复位a->watched。 */
    a->bypass_reached = 0;  /* 每次旁通独立计量。 */
    a->bypass_braked = 0;  /* 清零或复位a->bypass_braked。 */
    a->return_near = 0;  /* 清零或复位回线近障。 */
    a->centered = 0;  /* 清零或复位居中确认。 */
    a->return_extra_active = 0;  /* 清零或复位a->return_extra_active。 */
    a->rejoin = REJOIN_FIND;  /* 设置重新接线子状态，取值为REJOIN_FIND。 */
    a->acquire_missing = 0;  /* 清零或复位a->acquire_missing。 */
    a->forward_counts = 0;  /* 清零或复位确认期间的前进脉冲。 */
    a->line_seen_tick = now;  /* 设置黑线已检测标志时刻，取值为当前控制拍。 */
    a->saw_candidate = 0;  /* 清零或复位a->saw_candidate。 */
    a->seen_error=0;  /* 清零或复位已检测标志误差。 */
    a->verifying = 0;  /* 清零或复位a->verifying。 */
    a->side_cm = -1;  /* 计算并保存侧向厘米。 */
    a->clear_scans = 0;  /* 进入新阶段后重新统计净空次数。 */
    a->sweep_cycle_done = 0;  /* 清零或复位a->sweep_cycle_done。 */
    if (next != AVOID_BYPASS) a->sweep_cycle_min_cm = -1;  /* 下一避障阶段不等于旁通时，计算并保存a->sweep_cycle_min_cm。 */
    a->encoder_frame = at8236_encoder_frame();  /* 读取有效反馈帧序号，写入累计编码器帧序号。 */
    a->encoder_tick = now;  /* 设置最近有效编码器帧时刻，取值为当前控制拍。 */
    a->stage_requests = at8236_requests();  /* 计算并保存a->stage_requests。 */
    a->stage_frames = at8236_encoder_frame();  /* 读取有效反馈帧序号，写入a->stage_frames。 */
    a->stage_bytes = at8236_rx_bytes();  /* 计算并保存a->stage_bytes。 */
    a->stage_errors = at8236_rx_errors();  /* 计算并保存a->stage_errors。 */
}

/* 调用处已把左右目标置零。保留现场，即使随后关闭驱动板仍可查询。 */
static uint8_t fail(avoid_t *a, const char *reason)  /* 接口用途：保存故障原因并请求停车。 */
{
#if SERVO_ENABLE && SERVO_AVOID_LOOK_ENABLE  /* 编译时选择对应实现。 */
    servo_set_angle(SERVO_FRONT_DEG);  /* 设置舵机目标角。 */
#endif  /* 结束条件编译范围。 */
    a->failed_stage = a->state;  /* 设置a->failed_stage，取值为运行阶段。 */
    a->failure = reason;  /* 设置a->failure，取值为reason。 */
    a->state = AVOID_FAILED;  /* 设置运行阶段，取值为故障停车。 */
    return 1;  /* 返回1。 */
}

/* 各电机编码器反馈极性可能不同，按相对起点的行程绝对值换算。
 * 使用无符号差，累计编码器跨越32位边界时仍可处理。 */
static uint32_t pulses_from(uint32_t start, uint32_t current)  /* 接口用途：求相对起点的无符号轮程。 */
{
    uint32_t delta = current - start;  /* 计算并保存delta。 */
    return delta > 0x7fffffffu ? 0u - delta : delta;  /* 返回按条件选择两个候选值之一。 */
}

/* 第一次接管时，把车身当下的方向当作原线方向，横向位置定为零。
 * 保存左右编码器读数，下一帧才能计算这段时间各走了多远。 */
static void remember_lane(avoid_t *a)  /* 接口用途：保存绕障起点和原路线方向。 */
{
    a->pose_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);  /* 计算并保存a->pose_l。 */
    a->pose_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);  /* 计算并保存a->pose_r。 */
    a->signed_feedback = 0u;  /* 每次绕障重新验证驱动板的计数方式。 */
    a->lateral_mm = a->heading_rad = 0;  /* 计算并保存相对原道的横向距离。 */
    a->sign_l = a->sign_r = 1;  /* 计算并保存方向符号左。 */
}

/* 编码器极性取决于接线。绕障各段的行走方向已知，用上拍轮令的正负
 * 给行程加方向。转角按左右轮行程差计算，横向位移按这一小段的中间航向积分。 */
static void update_pose(avoid_t *a, uint32_t l, uint32_t r)  /* 接口用途：根据两轮行程差更新航向和横向位置。 */
{
    const float mm_per_count = (float)WHEEL_CIRCUMFERENCE_MM_Q / ENCODER_COUNTS_PER_WHEEL_REV;  /* 计算并保存mm_per_count。 */
    float dl = a->sign_l * mm_per_count * pulses_from(a->pose_l, l);  /* 计算并保存左轮行程增量。 */
    float dr = a->sign_r * mm_per_count * pulses_from(a->pose_r, r);  /* 计算并保存右轮行程增量。 */
    int8_t sign_l = l - a->pose_l > 0x7fffffffu ? -1 : 1;
    int8_t sign_r = r - a->pose_r > 0x7fffffffu ? -1 : 1;
    float angle;
    /* 反转时轮胎可能仍按上一个方向滑行。实际观察到计数方向反转后，
     * 用编码器自己的方向积分。只上报绝对值的板子沿用轮令判向。 */
    if (a->sign_l < 0 && sign_l == -a->forward_l && dl < -0.5f) a->signed_feedback |= 1u;
    if (a->sign_r < 0 && sign_r == -a->forward_r && dr < -0.5f) a->signed_feedback |= 2u;
    if (a->signed_feedback & 1u) dl = fabsf(dl) * sign_l * a->forward_l;
    if (a->signed_feedback & 2u) {
        dr = fabsf(dr) * sign_r * a->forward_r;
        /* 直到收到反向脉冲，才确认右轮能报告方向。之前按反转计入的正向余程
         * 需先抵销错误的负值，再补回正值，所以补两倍。单向计数器不会走这里。 */
        dr += 2.0f * a->coast_r_mm;
        a->coast_r_mm = 0.0f;
    } else if (a->state == AVOID_PARALLEL && a->side_clear && a->sign_r < 0 &&
               sign_r == a->forward_r && a->coast_r_mm == 0.0f && dr >= -20.0f) {
        a->coast_r_mm = -dr;  /* 只记录换向时第一帧短距离的正走回包。 */
    }
    angle = (dr - dl) / AVOID_TRACK_MM;  /* 计算并保存角度。 */
    a->lateral_mm += (dl + dr) * 0.5f * sinf(a->heading_rad + angle * 0.5f);  /* 相对原道的横向距离累加右侧增量。 */
    a->heading_rad += angle;  /* 相对原道的航向角累加右侧增量。 */
    a->pose_l = l;  /* 设置a->pose_l，取值为左。 */
    a->pose_r = r;  /* 设置a->pose_r，取值为右。 */
}

/* 光电探头只能看到黑白。先用里程限制可接受的位置与朝向，再用沿线
 * 行程确认连续性。宽黑、分簇、偏在外侧，或车仍在原地，都不能完成回线。 */
static uint8_t in_return_lane(const avoid_t *a)  /* 接口用途：检查车头和底盘是否都在原道附近。 */
{
    float front_y = a->lateral_mm + SENSOR_ROW_GAP_MM * sinf(a->heading_rad);  /* 计算并保存front_y。 */
    float limit = a->confirm_from_gap ? AVOID_GAP_LANE_MM : AVOID_LANE_MM;
    return fabsf(a->heading_rad) <= AVOID_REJOIN_HANDOFF_RAD &&
           fabsf(a->lateral_mm) <= limit && fabsf(front_y) <= AVOID_LANE_MM;
}

/* s 是前排本拍的判线结果，mm 是本段已走的毫米数。
 * 返回 1 表示位置、朝向和连续行程均满足回线条件，此时才允许交还循迹控制。
 * 里程推算只是"应该在哪"的估计；打滑会让它漂移，所以当光电已经连续确认
 * 一条窄线时，用更长的沿线行程替代横向位置预算，而不是一票否决。 */
static uint8_t original_line(avoid_t *a, const sensor_t *s, uint32_t mm)  /* 接口用途：核对原道位置及连续跟线里程。 */
{
    uint8_t center = s->raw == 4u || s->raw == 6u || s->raw == 12u;  /* 计算并保存中央位置。 */
    uint8_t lane = in_return_lane(a);
    /* 回线以中排为可选、前排五路为主：中排没接/没居中时不再一票否决。 */
    if (!center) {  /* 中央位置为零时。 */
        /* 中排有线时允许前排短暂落进探头间隙。空白路程不累计。 */
        if (s->raw || a->state==AVOID_SEEK || !mid_valid || mm - a->last_seen_mm > 8u) a->verifying = 0;  /* 任一条件成立时，清零或复位a->verifying。 */
        a->verify_blank = 1;  /* 将a->verify_blank置为1。 */
        return 0;  /* 返回0。 */
    }
    if (!a->verifying) {  /* a->verifying为零时。 */
        a->verified_mm = a->paired_mm = 0;  /* 计算并保存持续跟线确认距离。 */
    } else if (!a->verify_blank && mm >= a->last_seen_mm) {  /* 前面分支未命中，所列条件同时成立时。 */
        a->verified_mm += mm - a->last_seen_mm;  /* 持续跟线确认距离累加右侧增量。 */
        if (a->state!=AVOID_SEEK && mid_valid) a->paired_mm += mm - a->last_seen_mm;  /* 所列条件同时成立时，a->paired_mm累加右侧增量。 */
    }
    a->verifying = 1;  /* 将a->verifying置为1。 */
    a->verify_blank = 0;  /* 清零或复位a->verify_blank。 */
    a->last_seen_mm = mm;  /* 设置上次已检测标志毫米，取值为本段轮程毫米数。 */
    if (lane) {  /* lane非零时。 */
        if (a->state==AVOID_SEEK) return a->verified_mm >= AVOID_VERIFY_MM;  /* 运行阶段等于接线复核时，检查有效跟线距离是否达到复核要求。 */
        return a->paired_mm >= AVOID_VERIFY_MM || a->verified_mm >= SENSOR_ROW_GAP_MM;  /* 双排确认距离达标或跟线已走过排距即可通过。 */
    }
    /* 预算位置不在允许范围内时，只有"两排都在这条窄线上连续走完一个两排
     * 间距"这种强证据才交接（横向位置预算漂移时仍能回到原线）。
     * 单排证据不足以区分原线和旁边的平行线，因此不放宽。 */
    if (a->state==AVOID_SEEK) return 0;  /* 运行阶段等于接线复核时，返回0。 */
    return (uint8_t)(a->paired_mm >= SENSOR_ROW_GAP_MM && a->verified_mm >= SENSOR_ROW_GAP_MM);  /* 按接口类型返回(a->paired_mm >= SENSOR_ROW_GAP_MM && a->verified_mm >= SENSOR_ROW_GAP_MM)。 */
}

/* 主循环每拍询问避障是否接管。
 * eligible 表示当前路线允许启动避障；
 * 已启动后本函数自己管理阶段。
 * 返回 1 时调用者使用 *left 和 *right，包括要求两侧停车的情况。 */
/* now 是累计控制拍，echo 是本拍可用的测距结果，eligible 是调用者对当前路线是否适合发起绕障的判断。left/right 是输出指针，返回1时由本模块决定本拍左右轮动作。 */
uint8_t avoid_step(avoid_t *a, uint32_t now, int16_t echo, uint8_t eligible,
                   const sensor_t *s, int16_t *left, int16_t *right)  /* 接口用途：决定避障是否接管左右轮。 */
{
    uint32_t l, r, dl, dr, pulses, mm, goal;  /* 声明左、右、左轮行程增量、右轮行程增量、有效脉冲数、本段轮程毫米数、目标行程。 */
    uint32_t frame;  /* 声明帧。 */
    int16_t turn = 0, speed = 0;  /* 计算并保存避障半差速。 */
    /* 航向可信时，交接前把两排差距收至约半个探头间距。
     * 轮向未验证时容许原有偏差，由前排和沿线行程负责最后确认。 */
    float handoff_angle = a->signed_feedback == 3u ? AVOID_REJOIN_ALIGNED_RAD : AVOID_REJOIN_HANDOFF_RAD;
    float previous_heading = a->heading_rad;  /* 设置上次航向，取值为相对原道的航向角。 */
    int16_t last_l = a->last_l, last_r = a->last_r;  /* 计算并保存上次左。 */
    uint8_t watched = a->watched, stalled_l, stalled_r;  /* 计算并保存watched。 */
    uint8_t near = echo > 0 && echo <= (int16_t)OBSTACLE_STOP_CM;  /* 计算并保存近障。 */
    /* 提前返回的停车拍不参加下一拍的堵转判断。 */
    a->watched = 0;  /* 清零或复位a->watched。 */
    a->last_l = a->last_r = 0;  /* 计算并保存上次左。 */
    if (a->state != AVOID_FAILED) {  /* 运行阶段不等于故障停车时。 */
        a->diagnostic_age_ms = (now - a->entered) * CONTROL_PERIOD_MS;  /* 计算并保存a->diagnostic_age_ms。 */
        a->diagnostic_front = s->raw & 31u;  /* 计算并保存a->diagnostic_front。 */
    }

    if (a->state == AVOID_NORMAL) {  /* 运行阶段等于正常循迹时。 */
        /* 交接后短暂留给循迹稳定方向；紧急近障仍走下面的保护。 */
        if (a->handoff_guard) {  /* 交还循迹保护期非零时。 */
            uint32_t age = now - a->handoff_tick;  /* 计算并保存经过时间。 */
            if (age >= AVOID_HANDOFF_MS / CONTROL_PERIOD_MS) a->handoff_guard=0;  /* 求出判断式，非零才执行分支，清零或复位交还循迹保护期。 */
            /* 只延长循迹过渡；150ms后照常响应下一个前方障碍。 */
            else if (age < 150u / CONTROL_PERIOD_MS &&
                     !(echo > 0 && echo <= (int16_t)OBSTACLE_BRAKE_CM)) return 0;  /* 前面分支未命中，所列条件同时成立时，返回0。 */
        }

        /* 正前出现障碍后由双回波确认统一接管，首个转向固定向左。
         * 探头恰好偏向右侧时也不能在这里发出独立的向右轮令。 */
        if (near) eligible = 1;  /* 近障非零时，将eligible置为1。 */
        if (!AVOID_ENABLE || !eligible) { a->ahead = a->centered = 0; return 0; }  /* 任一条件成立时，计算并保存a->ahead，返回0。 */
        if (echo >= 0) {  /* 前方回波距离达到或超过0时。 */
            a->ahead = echo > 0 && echo <= (int16_t)AVOID_AHEAD_CM;  /* 计算并保存a->ahead。 */
            a->ahead_tick = now;  /* 设置a->ahead_tick，取值为当前控制拍。 */
        }
        /* 区域C可能在接近障碍时断线。只有入段时已对准直线且有
         * 近期前方障碍回波，才允许短距离沿原航向接近。 */
        /* 前排比中排早约120mm离开黑线。最近居中且已有前方回波时，
         * 中排两只内探头同时压线可提前接管；仅一只亮时可能正在纠偏。 */
        if (!near && s->lost && (!mid_mask || (mid_mask == 6u && mid_valid)) && a->ahead &&
            now - a->ahead_tick < 150u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
            if (++a->centered >= (uint8_t)AVOID_GAP_CONFIRM_TICKS) {  /* 求出判断式，非零才执行分支。 */
                enter(a, AVOID_GAP_APPROACH, now);  /* 转入AVOID_GAP_APPROACH，同时重置该段计时和里程基准。 */
                remember_lane(a);  /* 保存绕障起点和原路线方向。 */
                a->gap_started = now;  /* 设置a->gap_started，取值为当前控制拍。 */
                /* 车头已经朝前，仅切换到低速直行；在远处断线上不先停车等候。 */
                a->start_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);  /* 计算并保存起点左。 */
                a->start_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);  /* 计算并保存起点右。 */
                *left = *right = AVOID_GAP_SPEED;  /* 计算并保存左侧轮速目标。 */
                return 1;  /* 返回1。 */
            }
        } else a->centered = 0;  /* 前面分支未命中，清零或复位居中确认。 */
        if (!near) return 0;  /* 近障为零时，返回0。 */
    }
    /* 进入无线段后，孤立近回波只允许暂停确认，不能重新获得一整段
     * 盲行时间。起点与距离上限同样跨确认保留。 */
    if ((a->state == AVOID_GAP_APPROACH ||
        (a->state == AVOID_CONFIRM && a->confirm_from_gap)) &&
        now - a->gap_started > 14000u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
        *left = *right = 0;  /* 计算并保存左侧轮速目标。 */
        return fail(a, "TIMEOUT");  /* 记录"TIMEOUT"并退出本次避障处理。 */
    }
    if ((a->state == AVOID_NORMAL || a->state == AVOID_GAP_APPROACH) && near) {  /* 所列条件同时成立时。 */
        a->confirm_from_gap = a->state == AVOID_GAP_APPROACH &&
            !(s->raw == 2u || s->raw == 4u || s->raw == 6u || s->raw == 8u || s->raw == 12u);  /* 接近时已恢复中央窄线，则按正常连续线处理。 */  /* 计算并保存断线上接近障碍标志。 */
        if (a->state == AVOID_NORMAL) remember_lane(a);  /* 运行阶段等于正常循迹时，保存绕障起点和原路线方向。 */
        a->ahead = 0;  /* 清零或复位a->ahead。 */
        a->stripe_state = 0;  /* 清零或复位回线候选锁存。 */
        enter(a, AVOID_CONFIRM, now);  /* 转入AVOID_CONFIRM，同时重置该段计时和里程基准。 */
        /* 正常接近时先慢行一个测距周期，避免偶发回波造成点刹。 */
        a->brake_confirm = echo <= (int16_t)OBSTACLE_BRAKE_CM;  /* 计算并保存a->brake_confirm。 */
        *left = *right = a->brake_confirm ? 0 : AVOID_CONFIRM_SPEED;  /* 设置左侧轮速目标，取值为按条件选择两个候选值之一。 */
        return 1;  /* 返回1。 */
    }
    *left = *right = 0;  /* 计算并保存左侧轮速目标。 */
    if (a->state == AVOID_FAILED) return 1;  /* 运行阶段等于故障停车时，返回1。 */
    if (a->state == AVOID_CONFIRM) {  /* 运行阶段等于测距复核时。 */
        if (near) {  /* 近障非零时。 */
            /* 只有实际走过了一段无引导路面才按长断线处理。
             * 车头短暂夹在探头缝隙、马上就近障时，车身仍处在原线附近。 */
            if (a->confirm_from_gap) {
                uint32_t gap_l = pulses_from(a->start_l, (uint32_t)at8236_encoder_total(AT8236_CH_FL));
                uint32_t gap_r = pulses_from(a->start_r, (uint32_t)at8236_encoder_total(AT8236_CH_FR));
                uint32_t row = SENSOR_ROW_GAP_MM * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
                /* 两个超声波结果之间只有70 ms，编码器可能尚未回包。
                 * 受短赛道限速约束，前200 ms不可能走完120 mm排距。 */
                if (gap_l < row && gap_r < row && ((gap_l && gap_r) ||
                    (a->forward_l && a->forward_r &&
                     now - a->gap_started < 200u / CONTROL_PERIOD_MS)))
                    a->confirm_from_gap = 0u;  /* 复核成功后才改变回线方式，保留测距复核超时保护。 */
            }
            /* 正前测距参与选取左绕角度，S5 回正后的直行距离独立设定。 */
            float advance=echo*10.0f+AVOID_SONAR_AHEAD_MM+AVOID_OBJECT_MM*0.5f  /* 计算并保存advance。 */
                          -AVOID_HALF_BODY_MM*0.25f;  /* 按半车长的四分之一留出接近距离，近障时增大左绕角。 */
            /* 角度相对起绕前的原道方向。左转和右转共用这个值，
             * 避免远距离测距让斜边过于平缓；实际转够仍由编码器判断。 */
            a->leg_angle=fmaxf(AVOID_OUT_MIN_RAD,
                               fminf(AVOID_LEG_MAX_RAD,atan2f(AVOID_SIDE_MM,advance)));  /* 计算并保存绕障斜行角度。 */
            enter(a, AVOID_LEFT, now);  /* 转入AVOID_LEFT，同时重置该段计时和里程基准。 */
        } else if (echo > (int16_t)(OBSTACLE_STOP_CM + 5u) ||
                   now - a->entered > 350u / CONTROL_PERIOD_MS) {  /* 前面分支未命中，任一条件成立时。 */
            /* 只有明确变远或超时才撤销确认。0 或无新结果时继续慢行等待，
             * 避免一次漏检就把接近中的障碍放过去。 */
            enter(a, a->confirm_from_gap ? AVOID_GAP_APPROACH : AVOID_NORMAL, now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
            if (a->confirm_from_gap && echo > 0 && echo <= (int16_t)AVOID_AHEAD_CM) a->ahead_tick = now;  /* 所列条件同时成立时，设置a->ahead_tick，取值为当前控制拍。 */
            if (echo > (int16_t)OBSTACLE_STOP_CM && !a->brake_confirm) *left = *right = AVOID_CONFIRM_SPEED;  /* 所列条件同时成立时，计算并保存左侧轮速目标。 */
        } else if (now - a->entered <= 80u / CONTROL_PERIOD_MS && !a->brake_confirm) {  /* 前面分支未命中，所列条件同时成立时。 */
            *left = *right = AVOID_CONFIRM_SPEED;  /* 计算并保存左侧轮速目标。 */
        }
        return 1;  /* 返回1。 */
    }

    /* 右转、横穿和回正都要确认云台已看向车头。测得近障时先于
     * 里程达标、见线交接等提前返回处理，防止被下一阶段覆盖。 */
    if (a->state == AVOID_INWARD || a->state == AVOID_BACK ||
        a->state == AVOID_ALIGN || a->state == AVOID_SEEK) {  /* 任一条件成立时。 */
        if (!servo_at_front()) {  /* 检查括号内判据的反向结果。 */
            if ((now-a->entered)*CONTROL_PERIOD_MS >= 900u) return fail(a,"SONAR AIM");  /* 求出判断式，非零才执行分支，记录"SONAR AIM"并退出本次避障处理。 */
            return 1;  /* 返回1。 */
        }
        if (echo > 0 && echo <= (int16_t)OBSTACLE_BRAKE_CM) return fail(a,"BLOCKED");  /* 所列条件同时成立时，记录"BLOCKED"并退出本次避障处理。 */
        if (echo >= 0) {  /* 前方回波距离达到或超过0时。 */
            a->return_near = echo > 0 && echo <= (int16_t)OBSTACLE_STOP_CM;  /* 计算并保存回线近障。 */
            a->return_echo_tick = now;  /* 设置回线回波时刻，取值为当前控制拍。 */
        }
    }
    if (a->state == AVOID_LEFT && echo >= 0) {  /* 所列条件同时成立时。 */
        a->return_near = echo > 0 && echo <= (int16_t)OBSTACLE_BRAKE_CM;  /* 计算并保存回线近障。 */
        a->return_echo_tick = now;  /* 设置回线回波时刻，取值为当前控制拍。 */
    }
    l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);  /* 计算并保存左。 */
    r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);  /* 计算并保存右。 */
    frame = at8236_encoder_frame();  /* 读取有效反馈帧序号，写入帧。 */
    /* Compare successive samples, including during the settling interval.
     * Hold both motors while waiting for confirmation. Never integrate a rejected sample. */
    if (pulses_from(a->pose_l,l) > ENCODER_COUNTS_PER_WHEEL_REV * 10u ||
        pulses_from(a->pose_r,r) > ENCODER_COUNTS_PER_WHEEL_REV * 10u) {  /* 任一条件成立时。 */
        if (frame != a->encoder_frame) {  /* 求出判断式，非零才执行分支。 */
            a->encoder_frame=frame;  /* 设置累计编码器帧序号，取值为帧。 */
            a->jump_l=l; a->jump_r=r;  /* 设置a->jump_l，取值为左，设置a->jump_r，取值为右。 */
            if (++a->jump_frames >= 3u) return fail(a,"ENC JUMP");  /* 求出判断式，非零才执行分支，记录"ENC JUMP"并退出本次避障处理。 */
        }
        if (now-a->encoder_tick > (avoid_can_wait_encoder(a->state) ? ENCODER_RETRY_LIMIT_MS : AVOID_ENCODER_TIMEOUT_MS)/CONTROL_PERIOD_MS) return fail(a,"NO ENC");  /* 检查经过的节拍是否满足时间限制，记录"NO ENC"并退出本次避障处理。 */
        return 1;  /* 返回1。 */
    }
    if (frame != a->encoder_frame) {  /* 求出判断式，非零才执行分支。 */
        a->jump_frames=0;  /* 清零或复位a->jump_frames。 */
        if (((a->state == AVOID_SEEK && a->rejoin == REJOIN_VERIFY) ||
             (a->state == AVOID_BACK && a->verifying && (s->raw & 4u))) &&
            a->sign_l > 0 && a->sign_r > 0 && watched == 3u) {  /* 所列条件同时成立时。 */
            uint32_t fl = pulses_from(a->pose_l,l), fr = pulses_from(a->pose_r,r);  /* 求相对起点的无符号轮程，写入fl。 */
            a->forward_counts += fl < fr ? fl : fr;  /* 确认期间的前进脉冲累加右侧增量。 */
        }
        if (a->state == AVOID_LEFT && a->settling) {  /* 所列条件同时成立时。 */
            /* 停车后重取轮计数；第一帧可能还包含触发前循迹的差速。 */
            a->pose_l = l;  /* 设置a->pose_l，取值为左。 */
            a->pose_r = r;  /* 设置a->pose_r，取值为右。 */
        } else update_pose(a, l, r);  /* 前面分支未命中，根据两轮行程差更新航向和横向位置。 */
        a->encoder_frame = frame;  /* 设置累计编码器帧序号，取值为帧。 */
        a->encoder_tick = now;  /* 设置最近有效编码器帧时刻，取值为当前控制拍。 */
    }
    /* 先更新制动滑行产生的编码器位移，再暂停 S4/S5。
     * 本次调用入口已置零轮令，复测期间不能推进阶段或触发堵转助力。 */
    if (a->state == AVOID_PARALLEL || a->state == AVOID_BYPASS) {
        if (servo_sweep_front_blocked()) return fail(a, "BLOCKED");
        if (servo_sweep_checking()) {
            a->clear_scans = 0;
            a->sweep_cycle_done = 0;
            a->sweep_cycle_min_cm = -1;
            return 1;
        }
    }
    if (a->settling) {  /* a->settling非零时。 */
        /* 停稳后，两排看到同一条单线时可估计入弯前的微小偏角。
         * 传感器误差100约为一个前排探头间距，按15mm初估。 */
        if (a->state == AVOID_LEFT && mid_valid &&
            (s->raw == 1u || s->raw == 2u || s->raw == 4u || s->raw == 6u ||
             s->raw == 8u || s->raw == 12u || s->raw == 16u)) {  /* 所列条件同时成立时。 */
            a->lateral_mm = mid_error * 0.15f;  /* 计算并保存相对原道的横向距离。 */
            /* 前排中央和中排单个内探头最多只差半格，线宽和安装间隙
             * 就能造成这个差值。若将其全当作航向误差，绕障后会横漂数厘米。 */
            int16_t heading_error = s->error - mid_error;
            if (heading_error >= -50 && heading_error <= 50) heading_error = 0;
            a->heading_rad = heading_error * 0.15f / SENSOR_ROW_GAP_MM;  /* 计算并保存相对原道的航向角。 */
        }
        a->start_l = l;  /* 设置起点左，取值为左。 */
        a->start_r = r;  /* 设置起点右，取值为右。 */
        a->progressed = now;  /* 设置a->progressed，取值为当前控制拍。 */
        /* 至少留40ms给车轮换向。此后有新帧就以本帧为起点开始发力；
         * 编码器查询较慢时沿用原有200ms上限，掉帧仍由后面的保护处理。 */
        if (now-a->entered < 40u/CONTROL_PERIOD_MS ||
            (a->encoder_tick != now && now-a->entered < AVOID_PHASE_SETTLE_MS/CONTROL_PERIOD_MS))  /* 所列条件同时成立时。 */
            return 1;  /* 返回1。 */
        /* S2 和 S6 必须以停稳后的新累计帧为起点。等待时保持零轮令。
         * 不能把进入阶段时写入的时间当成已经收到编码器回包。 */
        if ((a->state == AVOID_LEFT || a->state == AVOID_INWARD) && a->encoder_tick != now) {  /* 所列条件同时成立时。 */
            if (now - a->encoder_tick >= ENCODER_RETRY_LIMIT_MS / CONTROL_PERIOD_MS)  /* 检查经过的节拍是否满足时间限制。 */
                return fail(a, "NO ENC");  /* 记录"NO ENC"并退出本次避障处理。 */
            return 1;  /* 返回1。 */
        }
        a->settling = 0;  /* 清零或复位a->settling。 */
    }
    /* 以本段起点为参照分别求左右轮走过的脉冲数。
     * 比如左轮走了 100 个、右轮只走 60 个，这段只按 60 个计进度，避免一侧空转把动作提前结束。 */
    dl = pulses_from(a->start_l, l);  /* 求相对起点的无符号轮程，写入左轮行程增量。 */
    dr = pulses_from(a->start_r, r);  /* 求相对起点的无符号轮程，写入右轮行程增量。 */
    pulses = dl < dr ? dl : dr; /* 两侧都须实际走到；一侧堵转不能靠另一侧跳段 */

    /* 初次碰到最右路不能当作已回线。若已锁定原线且有双轮方向证据，
     * 后续短时右偏应接着纠偏，不能退回高速斜穿，尤其不能据此完成交接。 */
    if (a->state == AVOID_BACK && s->raw && !(s->raw & 7u) &&
        !(a->signed_feedback == 3u && !a->confirm_from_gap && a->stripe_state &&
          now - a->line_seen_tick <= 400u / CONTROL_PERIOD_MS && fabsf(a->heading_rad) < 0.90f &&
          fabsf(a->lateral_mm) < 110.0f && now-a->encoder_tick <= PACE_STALE_MS/CONTROL_PERIOD_MS)) {  /* 所列条件同时成立时。 */
        a->stripe_state = 0;  /* 清零或复位回线候选锁存。 */
        a->verifying = 0;  /* 清零或复位a->verifying。 */
        a->forward_counts = 0;  /* 清零或复位确认期间的前进脉冲。 */
        a->centered = a->limit_center_ticks = 0;  /* 计算并保存居中确认。 */
    }
    mm = pulses * WHEEL_CIRCUMFERENCE_MM_Q / ENCODER_COUNTS_PER_WHEEL_REV;  /* 计算并保存本段轮程毫米数。 */
    if (a->state == AVOID_BACK && mm >= AVOID_BACK_LIMIT_MM && !a->limit_check) {
        a->limit_check = 1u;  /* 即使有平行黑线，也不允许无限期跟随候选线。 */
        a->limit_tick = now;
    }
    if (now - a->entered > 14000u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
        if (a->state!=AVOID_BACK) return fail(a,"TIMEOUT");  /* 运行阶段不等于斜行寻线时，记录"TIMEOUT"并退出本次避障处理。 */
        if (!a->limit_check) { a->limit_check=1; a->limit_tick=now; }  /* 上限复核标志为零时，将上限复核标志置为1，设置上限时刻，取值为当前控制拍。 */
    }
    /* S7 回切：编码器停更时不用旧航向。先等轮计数恢复；如果前排
     * 左两路已经接线，允许短时间用光电低速纠偏，由前、中两排确认回正。 */
    if (a->state == AVOID_BACK &&
        now-a->encoder_tick > AVOID_ENCODER_TIMEOUT_MS/CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
        uint8_t bits=s->raw & 31u;  /* 计算并保存本拍黑线位。 */
        uint8_t groups=bits & (uint8_t)~(bits<<1);  /* 左移到对应位再参与计算，写入各簇黑线的起始位。 */
        uint8_t narrow=groups && !(groups & (groups-1u)) &&
                       !(bits & (bits<<1) & (bits<<2));  /* 左移到对应位再参与计算，写入窄线。 */
        a->verifying=0; /* 编码器暂停期间不累计弯道确认行程。 */
        if (now-a->encoder_tick >= 1600u/CONTROL_PERIOD_MS) return fail(a,"NO ENC");  /* 检查经过的节拍是否满足时间限制，记录"NO ENC"并退出本次避障处理。 */
        if (echo>0 && echo <= (int16_t)OBSTACLE_BRAKE_CM) return fail(a,"BLOCKED");  /* 所列条件同时成立时，记录"BLOCKED"并退出本次避障处理。 */
        /* 黑线可以直接落在中央，不一定先扫过左侧。只接受一簇窄线，
         * 右侧单独压线和全黑路口都不会触发。 */
        if (narrow && (bits & (AVOID_REJOIN_MASK | 4u))) a->stripe_state=1;  /* 所列条件同时成立时，将回线候选锁存置为1。 */
        if (a->stripe_state && narrow && (!a->confirm_from_gap || (bits & 4u))) {  /* 所列条件同时成立时。 */
            int16_t correction=(int16_t)(STEER_SIGN*s->error/4);  /* 计算并保存修正量。 */
            if (bits & 4u) {  /* 按位检查指定信号，依据结果决定是否执行。 */
                /* 掉帧复核只用前排，接线后中央连续见窄线四拍才交接。
                 * 相邻两探头同时见黑也能跟随，但丢掉中央就重新计数。 */
                if (++a->centered >= 4u) {  /* 求出判断式，非零才执行分支。 */
                    a->completed++;  /* a->completed加一。 */
                    enter(a,AVOID_NORMAL,now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
                    a->handoff_tick=now; a->handoff_guard=1;  /* 设置交接时刻，取值为当前控制拍，将交还循迹保护期置为1。 */
                    return 0;  /* 返回0。 */
                }
            } else a->centered=0;  /* 前面分支未命中，清零或复位居中确认。 */
            *left=65-correction; *right=65+correction;  /* 计算并保存左侧轮速目标，计算并保存右侧轮速目标。 */
            a->sign_l=a->sign_r=1;  /* 计算并保存方向符号左。 */
        } else a->centered=0;  /* 前面分支未命中，清零或复位居中确认。 */
        return 1;  /* 返回1。 */
    }
    if (a->state==AVOID_BACK) a->centered=0; /* 新帧已恢复，结束掉帧确认窗口。 */
    /* 暂停时左右轮输出保持函数入口的零值。保留上一次方向符号，
     * 用下一帧的累计差值补算停轮前的转角，不重置航向。 */
    if (((a->state == AVOID_LEFT || a->state == AVOID_INWARD) && now-a->encoder_tick >= INWARD_PAUSE_MS / CONTROL_PERIOD_MS) ||
        now - a->encoder_tick > AVOID_ENCODER_TIMEOUT_MS / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
        /* S2 至 S6 先停轮等新累计帧。等帧期间保留里程和航向，恢复后继续当前动作。 */
        if (avoid_can_wait_encoder(a->state) && now - a->encoder_tick < ENCODER_RETRY_LIMIT_MS / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
            a->progressed = now;  /* 设置a->progressed，取值为当前控制拍。 */
            return 1;  /* 返回1。 */
        }
        return fail(a, "NO ENC");  /* 记录"NO ENC"并退出本次避障处理。 */
    }
    /* 行程仍用于判断是否转够90度。堵转则只看近期有没有实际转动，
     * 即使回正时反转、或另一侧已经多走一段，也能正确判断。 */
    if (!(watched & 1u) || pulses_from(a->mark_l,l) >= 7u) {  /* 任一条件成立时。 */
        a->mark_l=l; a->moved_l=now;  /* 设置a->mark_l，取值为左，设置a->moved_l，取值为当前控制拍。 */
    }
    if (!(watched & 2u) || pulses_from(a->mark_r,r) >= 7u) {  /* 任一条件成立时。 */
        a->mark_r=r; a->moved_r=now;  /* 设置a->mark_r，取值为右，设置a->moved_r，取值为当前控制拍。 */
    }
    stalled_l = now - a->moved_l > TURN_STALL_STOP_MS / CONTROL_PERIOD_MS;  /* 计算并保存stalled_l。 */
    stalled_r = now - a->moved_r > TURN_STALL_STOP_MS / CONTROL_PERIOD_MS;  /* 计算并保存stalled_r。 */
    /* S2任一侧单独起步困难时，卸掉另一侧。仍按最初停转时刻限时；
     * 两帧之间只等反馈，不把等待间隔误判为助力失败。 */
    if (a->state == AVOID_LEFT && stalled_l != stalled_r &&
        now - (stalled_l ? a->moved_l : a->moved_r) <=
            (TURN_STALL_STOP_MS + 350u) / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
        a->watched = stalled_l ? 1u : 2u;  /* 设置a->watched，取值为按条件选择两个候选值之一。 */
        if (now - a->encoder_tick <= 100u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            if (stalled_l) { *left = -AVOID_PIVOT_ASSIST; a->sign_l = -1; }  /* stalled_l非零时，计算并保存左侧轮速目标，计算并保存方向符号左。 */
            else { *right = AVOID_PIVOT_ASSIST; a->sign_r = 1; }  /* 前面分支未命中，设置右侧轮速目标，取值为AVOID_PIVOT_ASSIST，将方向符号右置为1。 */
        }
        return 1;  /* 返回1。 */
    }
    if (stalled_l || stalled_r) {  /* 任一条件成立时。 */
        /* S3 正在等待计数时先停轮；下一帧到达后再判断位移。
         * 保留监视起点，防止间歇到达的零位移帧反复重置堵转计时。 */
        if (a->state == AVOID_OFFSET && a->encoder_tick != now) {  /* 所列条件同时成立时。 */
            a->watched = watched;  /* 设置a->watched，取值为watched。 */
            return 1;  /* 返回1。 */
        }
        if (avoid_can_wait_encoder(a->state) ||
            a->state == AVOID_BACK || a->state == AVOID_ALIGN)  /* 任一条件成立时。 */
            return fail(a, stalled_l && stalled_r ? "NO MOVE LR" : stalled_l ? "NO MOVE L" : "NO MOVE R");  /* 记录stalled_l && stalled_r ? "NO MOVE LR" : stalled_l ? "NO MOVE L" : "NO MOVE R"并退出本次避障处理。 */
        return fail(a, "NO MOVE");  /* 记录"NO MOVE"并退出本次避障处理。 */
    }
    a->progressed = now-a->moved_l > now-a->moved_r ? a->moved_l : a->moved_r;  /* 设置a->progressed，取值为按条件选择两个候选值之一。 */
    /* 把轮子转过的圈数乘轮周即为路程。
     * 先乘后除保留小于一圈的行程；
     * 整型除法会舍去不足一毫米的部分。 */
    /* 转90度时，每侧轮心理论走过直径为轮距的圆周的四分之一。 */
    goal = (AVOID_TRACK_MM * 31416u + 20000u) / 40000u;  /* 计算并保存目标行程。 */
    switch (a->state) {  /* 按当前值分派到对应的 case 分支。 */
    case AVOID_GAP_APPROACH:  /* 处理断线接近。 */
        /* 两探头之间的短空白也可能进入这个状态。前进尚不足一个排距就连续看见
         * 单条内侧线时，允许退出慢行。低速下 1.8 秒可能只走了半排距，
         * 此时用中排内侧和前排核对方向（误差相差不超过半格），同时确认
         * 车还在原道附近、两轮已前进且反馈新鲜。两种情况均要连看四拍。
         * 已经跨过整个排距时走下方正常验证，不靠这条短缝规则认旁线。 */
        if (mm < SENSOR_ROW_GAP_MM &&
            (now - a->gap_started < 1800u / CONTROL_PERIOD_MS ||
             (mid_valid && (mid_mask == 2u || mid_mask == 4u || mid_mask == 6u) &&
              s->error - mid_error >= -50 && s->error - mid_error <= 50 &&
              now - a->encoder_tick <= 150u / CONTROL_PERIOD_MS && mm && in_return_lane(a))) &&
            (s->raw == 2u || s->raw == 4u || s->raw == 6u || s->raw == 8u || s->raw == 12u)) {
            if (++a->centered >= 4u) {
                a->ahead = 0;
                enter(a, AVOID_NORMAL, now);
                a->handoff_tick = now; a->handoff_guard = AVOID_GAP_GUARD;
                return 0;
            }
        } else a->centered = 0;
        if (original_line(a, s, mm)) {  /* 求出判断式，非零才执行分支。 */
            a->ahead = 0;  /* 清零或复位a->ahead。 */
            enter(a, AVOID_NORMAL, now);  /* 转入AVOID_NORMAL，同时重置该段计时和里程基准。 */
            return 1;  /* 返回1。 */
        }
        if (echo > 0 && echo <= (int16_t)AVOID_AHEAD_CM) a->ahead_tick = now;  /* 所列条件同时成立时，设置a->ahead_tick，取值为当前控制拍。 */
        if (mm >= (AVOID_GAP_LIMIT_CM - OBSTACLE_STOP_CM) * 10u + 50u) return fail(a, "GAP LIMIT");  /* 求出判断式，非零才执行分支，记录"GAP LIMIT"并退出本次避障处理。 */
        if (now - a->ahead_tick >= 450u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            /* 只是前方回波消失（环岛出口/短断线），不应判故障；交回循迹继续找线。 */
            enter(a, AVOID_NORMAL, now);  /* 转入AVOID_NORMAL，同时重置该段计时和里程基准。 */
            return 0;  /* 返回0。 */
        }
        speed = AVOID_GAP_SPEED;  /* 设置前进速度目标，取值由 AVOID_GAP_SPEED 配置。 */
        break;  /* 退出本层循环或选择结构。 */
    case AVOID_LEFT:  /* 处理左转避障。 */
        /* 云台在左转期间保持朝车头，测量车身下一步朝向的净空。 */
        if (a->heading_rad >= a->leg_angle) {  /* 求出判断式，非零才执行分支。 */
            enter(a,AVOID_OFFSET,now); return 1;  /* 切换避障阶段，同时重置该段计时和里程基准，返回1。 */
        }
        goal=mm+1u+(uint32_t)((a->leg_angle-a->heading_rad)*AVOID_TRACK_MM*0.5f);  /* 计算并保存目标行程。 */
        turn = AVOID_PIVOT_SPEED;  /* 设置避障半差速，取值为AVOID_PIVOT_SPEED。 */
        break;  /* 退出本层循环或选择结构。 */
    case AVOID_ALIGN:  /* 处理航向对正。 */
        /* 以避障前原线的朝向为零。横穿斜了几度，就少转或多转几度，
         * 否则固定转90度会把横穿时的角度误差原样带回直线。 */
        if (fabsf(a->heading_rad) < 0.035f ||
            (a->heading_rad * previous_heading < 0.0f && fabsf(a->heading_rad) <= 0.12f)) {  /* 所列条件同时成立时。 */
            enter(a, AVOID_SEEK, now);  /* 转入AVOID_SEEK，同时重置该段计时和里程基准。 */
            return 1;  /* 返回1。 */
        }
        turn = a->heading_rad < 0 ? AVOID_PIVOT_SPEED : -AVOID_PIVOT_SPEED;  /* 设置避障半差速，取值为按条件选择两个候选值之一。 */
        goal = mm + 1u + (uint32_t)(fabsf(a->heading_rad) * (AVOID_TRACK_MM * 0.5f));  /* 计算并保存目标行程。 */
        break;  /* 退出本层循环或选择结构。 */
    case AVOID_PARALLEL:  /* 处理回正。 */
        /* 沿本次计算的斜边向左前行，直到底盘让开障碍。 */
        goal=mm+30u;  /* 计算并保存目标行程。 */
        a->sweep_cycle_done = 0;  /* 清零或复位a->sweep_cycle_done。 */
        /* 即使航向估算偏小，也不能无限延长向左前方的斜边。 */
        if (a->lateral_mm < AVOID_SIDE_MM && !a->side_clear &&
            mm < AVOID_SIDE_MM / fmaxf(0.25f, sinf(a->leg_angle)) + 80u) {  /* 所列条件同时成立时。 */
            /* 车头朝左时右扫可能越过障碍物，零回波代表未测得距离。
             * 限速走完编码器给出的斜边。正前近障仍由上方锁存停车，
             * S5 只在连续两次完整右扫净空时才可以右转。 */
            speed = a->sweep_cycle_min_cm == 0 ? AVOID_CONFIRM_SPEED : AVOID_SPEED;
            turn=(int16_t)(80.0f*(a->leg_angle + 0.08f*a->lateral_mm/AVOID_SIDE_MM - a->heading_rad));  /* 计算并保存避障半差速。 */
        } else {  /* 前面分支未命中。 */
            /* 已完成侧移，仅靠左右轮反向原地回正。侧向回波无效留到
             * S5复测；本拍仍须有编码器反馈，并服从前方近障停车。 */
            a->side_clear=1;  /* 将侧向离开确认置为1。 */
            if (a->heading_rad <= 0.025f) { enter(a,AVOID_BYPASS,now); return 1; }  /* 相对原道的航向角不超过0.025f时，切换避障阶段，同时重置该段计时和里程基准，返回1。 */
            turn=-AVOID_PIVOT_SPEED;  /* 计算并保存避障半差速。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case AVOID_INWARD:  /* 处理右转回线。 */
        if (a->heading_rad <= -(inward_leg(a) + AVOID_RETURN_EXTRA_RAD)) { enter(a,AVOID_BACK,now); return 1; }  /* 求出判断式，非零才执行分支，切换避障阶段，同时重置该段计时和里程基准，返回1。 */
        goal=mm+30u;  /* 计算并保存目标行程。 */
        turn = -AVOID_PIVOT_SPEED;  /* 计算并保存避障半差速。 */
        break;  /* 退出本层循环或选择结构。 */
    /* 第一次左转完成后，此处的“前进”在原路线坐标里是向左横移，目标是让底盘与障碍侧面错开。 */
    case AVOID_OFFSET:  /* 处理左侧移出。 */
        goal = AVOID_OFFSET_MM;  /* 设置目标行程，取值为AVOID_OFFSET_MM。 */
        speed = AVOID_SPEED;  /* 设置前进速度目标，取值为AVOID_SPEED。 */
        break;  /* 退出本层循环或选择结构。 */
    case AVOID_BYPASS:  /* S5。回正后双轮单独计程，斜行和转向不抵扣。 */
    {
        goal = AVOID_BYPASS_MM;
        if (mm >= goal) a->bypass_reached = 1u;
        /* 一拍是一次完成的向右扫描。回扫、旧结果和控制周期不能重复计数。
         * 边走边记录。无有效测量或任一近障都打断连续净空。 */
        if (a->sweep_cycle_done) {
            a->sweep_cycle_done = 0;
            if (a->sweep_cycle_min_cm == 0 ||
                a->sweep_cycle_min_cm > (int16_t)AVOID_SIDE_PRESENT_CM) {
                if (a->clear_scans < 2u) ++a->clear_scans;
            } else a->clear_scans = 0;
        }
        /* 新的近障比先前的扫描结果优先，包括刚好达到目标的这一拍。 */
        if (a->side_cm > 0 && a->side_cm <= (int16_t)AVOID_SIDE_PRESENT_CM)
            a->clear_scans = 0;
        /* 固定朝前测距时，即便恰好在到点这一拍制动，也要等正前恢复净空。 */
        if (a->bypass_braked) {
            if (now - a->bypass_brake_tick >= 400u / CONTROL_PERIOD_MS)
                return fail(a, "BLOCKED");
            if (echo <= (int16_t)OBSTACLE_BRAKE_CM) return 1;
            a->bypass_braked = 0;
        }
        if (echo > 0 && echo <= (int16_t)OBSTACLE_BRAKE_CM) {
            a->bypass_braked = 1;
            a->bypass_brake_tick = now;
            return 1;
        }
        if (a->bypass_reached) {
            /* 到点后不再发前进轮令。两次完整净空已齐就当拍进入原地右转。 */
            if (a->clear_scans >= 2u) enter(a, AVOID_INWARD, now);
            return 1;
        }
        /* 距目标越近越平缓，减小编码器分帧和惯性造成的过冲。 */
        speed = a->sweep_cycle_min_cm == 0 ?
            (a->signed_feedback == 3u ? AVOID_CONFIRM_SPEED : AVOID_RETURN_EXTRA_SPEED) : AVOID_SPEED;
        if (a->signed_feedback == 3u && mm < goal && goal - mm < 28u) {
            int16_t cap = 48 + (int16_t)(goal - mm) * 2;
            if (speed > cap) speed = cap;
        }
        break;  /* 退出本层循环或选择结构。 */
    }
    case AVOID_BACK:
        /* 未压到原线时的右二可能只是横穿，不能给接弯计数。 */
        if (s->raw != 8u || !a->stripe_state || !a->verifying || a->limit_check)
            a->back_right_ticks = 0;
        /* 超过预计轮程后继续低速找线。里程可能因打滑漂移，不能用预计横坐标
         * 否决前排连续读到的中央窄线。仅右侧、宽黑和全白均不能交接。 */
        if (a->limit_check) {  /* 上限复核标志非零时。 */
            if (echo>0 && echo <= (int16_t)OBSTACLE_BRAKE_CM) return fail(a,"BLOCKED");  /* 所列条件同时成立时，记录"BLOCKED"并退出本次避障处理。 */
            if (s->raw==4u || s->raw==6u || s->raw==12u) {  /* 任一条件成立时。 */
                if (a->confirm_from_gap && !in_return_lane(a)) {
                    enter(a, AVOID_SEEK, now);  /* 断线后远处的平行线不能仅凭三拍中央见黑放行。 */
                    return 1;
                }
                if (++a->limit_center_ticks>=3u) {  /* 检查经过的节拍是否满足时间限制。 */
                    a->completed++;  /* a->completed加一。 */
                    enter(a,AVOID_NORMAL,now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
                    a->handoff_tick=now; a->handoff_guard=1;  /* 设置交接时刻，取值为当前控制拍，将交还循迹保护期置为1。 */
                    return 0;  /* 返回0。 */
                }
                /* Keep rolling while confirming the central stripe. */
                if (mm < AVOID_BACK_LIMIT_MM && now-a->entered <= 14000u/CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                    speed=65;  /* 设置前进速度目标，取值为65。 */
                    break;  /* 退出本层循环或选择结构。 */
                }
            } else a->limit_center_ticks=0;  /* 前面分支未命中，清零或复位上限中央位置拍数。 */
            /* 仅全白或右侧先扫到线时沿原方向继续靠近；中央/左侧随时接管。 */
            if (!a->stripe_state && (s->raw == 0 || s->raw == 8 || s->raw == 16 || s->raw == 24) &&
                mm < AVOID_BACK_LIMIT_MM &&
                now-a->entered <= 14000u/CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                a->limit_tick=now;  /* 设置上限时刻，取值为当前控制拍。 */
                speed=AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT;  /* 计算并保存前进速度目标。 */
                break;  /* 退出本层循环或选择结构。 */
            }
            /* 左侧已压线时原地小幅找中央，避免停着等线自行移动。 */
            if (s->raw==1u || s->raw==2u || s->raw==3u) {  /* 任一条件成立时。 */
                *left=-AVOID_PIVOT_SPEED; *right=AVOID_PIVOT_SPEED;  /* 计算并保存左侧轮速目标，设置右侧轮速目标，取值为AVOID_PIVOT_SPEED。 */
                a->sign_l=-1; a->sign_r=1;  /* 计算并保存方向符号左，将方向符号右置为1。 */
            }
            if (a->stripe_state && (s->raw==8u || s->raw==16u || s->raw==24u)) {  /* 所列条件同时成立时。 */
                *left=AVOID_PIVOT_SPEED; *right=-AVOID_PIVOT_SPEED;  /* 设置左侧轮速目标，取值为AVOID_PIVOT_SPEED，计算并保存右侧轮速目标。 */
                a->sign_l=1; a->sign_r=-1;  /* 将方向符号左置为1，计算并保存方向符号右。 */
            }
            /* 最后两拍才见中央时，留足三拍确认；最多多等20ms。 */
            if (a->limit_center_ticks && now-a->limit_tick <
                (AVOID_APPROACH_GRACE_MS + (a->stripe_state ? 670u : 320u))/CONTROL_PERIOD_MS) return 1;  /* 所列条件同时成立时，返回1。 */
            if (now-a->limit_tick >= (AVOID_APPROACH_GRACE_MS + (((a->stripe_state || (s->raw & 3u)) && s->raw) ? 650u : 300u))/CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                *left=*right=0;  /* 计算并保存左侧轮速目标。 */
                /* 前排全白：停稳复核后仍没有任何线，说明回切行程或航向偏差较大，
                 * 交给 S9 原地扫线再找一次，而不是直接锁存停车。
                 * 看到的是右侧/非原线的黑线则仍然停车，避免跟着旁线走。 */
                if (!(s->raw & 31u) || a->stripe_state || (s->raw & 3u)) { enter(a, AVOID_SEEK, now); return 1; }  /* 任一条件成立时，转入AVOID_SEEK，同时重置该段计时和里程基准，返回1。 */
                return fail(a,"NO LINE");  /* 记录"NO LINE"并退出本次避障处理。 */
            }
            return 1;  /* 返回1。 */
        }
        /* 弯道的切线方向与避障前的直线不同。先看前排是否沿窄线
         * 连续走过一段距离；满足条件后按当前黑线交接，无需回到旧航向。
         * 中排也压在内侧时缩短确认距离，断线路段则加长，排除短黑块。 */
        {
            uint8_t central=s->raw==4u || s->raw==6u || s->raw==12u;  /* 计算并保存central。 */
            /* 中央窄线直接启动前排跟随，无需中排或预计位置确认。 */
            if (central) {  /* central非零时。 */
                uint32_t needed=a->confirm_from_gap ? SENSOR_ROW_GAP_MM/2u : (AVOID_VERIFY_MM+1u)/2u;  /* 按条件选择两个候选值之一，写入needed。 */
                uint32_t travel;  /* 声明累计轮程。 */
                /* 进入仅前排模式后重新计算沿线行程，排除横穿时的旧脉冲。 */
                if (!a->verifying) {  /* a->verifying为零时。 */
                    a->verifying=1;
                    a->forward_counts=0;  /* 清零或复位确认期间的前进脉冲。 */
                }
                a->last_seen_mm = mm;  /* 只登记前排居中时的里程；侧线和空白不能增加可信度。 */
                travel=a->forward_counts*WHEEL_CIRCUMFERENCE_MM_Q/ENCODER_COUNTS_PER_WHEEL_REV;
                /* 低速打滑和反转会让纯里程推算的横向偏差逐渐漂移。
                 * 原道连续、已经接住中央窄线时，用前排线位小步修正漂移。
                 * 断线路段仍要保持独立位姿核验，不能拿旁边的黑线自证回线。 */
                /* 连续障碍之间可能没有足够长的匀速段用于轮向标定。
                 * 此时只采信前排单独居中、两轮正走已有7个脉冲且接近平行的样本。
                 * 估计修正本身不代表完成回线，停车距离上限依然有效。 */
                if (!a->confirm_from_gap && a->stripe_state &&
                    (a->signed_feedback == 3u || (s->raw == 4u && a->forward_counts >= 7u &&
                     fabsf(a->heading_rad) < 0.25f && watched == 3u &&
                     a->sign_l > 0 && a->sign_r > 0 &&
                     now - a->encoder_tick <= 150u / CONTROL_PERIOD_MS)) &&
                    fabsf(a->heading_rad) < 0.65f && fabsf(a->lateral_mm) < 95.0f) {
                    float observed = s->error * 0.15f - SENSOR_ROW_GAP_MM * sinf(a->heading_rad);
                    float residual = observed - a->lateral_mm;
                    if (residual > 0.65f) residual = 0.65f;
                    if (residual < -0.65f) residual = -0.65f;
                    a->lateral_mm += residual;
                }
                /* 这两种提前交接都要求中央单点、双轮已确认方向、最近有真实反馈。
                 * 临时掉包可以保留已验证的记录，不能凭旧的车头位置提前放行。 */
                if (s->raw == 4u && !a->confirm_from_gap && a->stripe_state &&
                    a->signed_feedback == 3u && now - a->encoder_tick <= 150u / CONTROL_PERIOD_MS) {
                    if (travel >= AVOID_VERIFY_MM / 3u && fabsf(a->lateral_mm) <= 22.0f) {
                        /* 已沿线走过 15 mm，车心离原线不超过 22 mm，允许约 10° 的余角。 */
                        needed = AVOID_VERIFY_MM / 3u;
                        handoff_angle = AVOID_REJOIN_EARLY_RAD;
                    }
                    /* 若轮程反推的前排位置也和中央探头一致，15 mm 即可交接。
                     * 允许约 0.25 rad 的余角。前后排距 120 mm 对应横向约 30 mm，
                     * 所以车心还须在两个探头间距内，不能只看中央一瞬间的读数。 */
                    if (travel >= AVOID_VERIFY_MM / 3u && fabsf(a->lateral_mm) <= FRONT_PITCH_MM * 2u &&
                        fabsf(a->lateral_mm + SENSOR_ROW_GAP_MM * sinf(a->heading_rad)) <= FRONT_PITCH_MM * 0.5f)
                    {
                        needed = AVOID_VERIFY_MM / 3u;
                        handoff_angle = 0.25f;
                    }
                }
                if (travel >= needed &&
                    (a->signed_feedback != 3u || fabsf(a->heading_rad) <= handoff_angle) &&
                    (a->confirm_from_gap ? in_return_lane(a) :
                     (fabsf(a->lateral_mm) <= AVOID_LANE_MM || travel >= SENSOR_ROW_GAP_MM)) &&
                    !(echo>0 && echo <= (int16_t)OBSTACLE_BRAKE_CM)) {  /* 所列条件同时成立时。 */
                    a->completed++;  /* a->completed加一。 */
                    enter(a,AVOID_NORMAL,now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
                    a->handoff_tick=now; a->handoff_guard=1;  /* 设置交接时刻，取值为当前控制拍，将交还循迹保护期置为1。 */
                    return 0;  /* 返回0。 */
                }
                if ((fabsf(a->heading_rad)<0.95f || fabsf(a->lateral_mm)<=AVOID_LANE_MM) && (!a->stripe_state || fabsf(a->heading_rad)>=handoff_angle || a->confirm_from_gap)) {  /* 所列条件同时成立时。 */
                    /* 用航向前馈消除回切角度，前排线位校正剩余误差。 */
                    a->stripe_state=1;  /* 将回线候选锁存置为1。 */
                    a->line_seen_tick=now; a->seen_error=s->error;  /* 设置黑线已检测标志时刻，取值为当前控制拍，设置已检测标志误差，取值为偏差。 */
                    speed=107;  /* 前排压到线时底盘仍可能斜着，不能立刻清空转向。 */
                    if (a->signed_feedback == 3u && !a->confirm_from_gap) {
                        /* 斜向回线时，车速取沿线投影，航向纠偏与 sin(偏角) 成正比。
                         * 使用同一系数跨过回中区，消除在 -0.32 rad 两侧反复切档。
                         * 59 约为理想前探点增益 110 × 150 / (2 × 120) 的 86%，给轮胎滞后留余量。 */
                        const float gain = 59.0f;
                        speed = (int16_t)(110.0f * cosf(a->heading_rad));
                        if (speed < 30) speed = 30;
                        turn = (int16_t)(STEER_SIGN*s->error/3 - gain*sinf(a->heading_rad));
                    } else turn=(int16_t)(STEER_SIGN*s->error/2);  /* 尚无双轮方向证据，按前排偏差回正。 */
                    break;  /* 退出本层循环或选择结构。 */
                }
            } else {
                /* 接近原道时，窄线可能在中央与相邻探头之间来回移动。
                 * 左二、右二只保留上一段验证里程，不能增加它或触发提前交接。
                 * 跑出预期车道、轮向不可靠或者反馈过期，放弃邻点带来的宽限。 */
                uint8_t rolling = a->signed_feedback == 3u && !a->confirm_from_gap;
                uint8_t adjacent = rolling && (s->raw == 2u || s->raw == 8u) &&
                    fabsf(a->lateral_mm) <= AVOID_LANE_MM &&
                    now - a->encoder_tick <= PACE_STALE_MS / CONTROL_PERIOD_MS;
                uint32_t unseen = now - a->line_seen_tick; /* 空白持续时间，单位是控制拍。 */
                uint8_t expired = rolling ?
                    (fabsf(a->heading_rad) > 2.0f * AVOID_REJOIN_EARLY_RAD ||
                     mm - a->last_seen_mm > SENSOR_ROW_GAP_MM / 2u ||
                     unseen > 400u / CONTROL_PERIOD_MS) :
                    (fabsf(a->heading_rad) > AVOID_REJOIN_HANDOFF_RAD ||
                     unseen > 60u / CONTROL_PERIOD_MS);
                /* 只允许短暂全白或仍在原道附近的相邻单点，分组线和宽黑立即重验。 */
                /* 右弯紧挨障碍时，前排先稳定跟住中央，再移到右二。
             * 与刚回线时只有右侧碰线不同，必须已沿中央线前进且车心已接近原道。
             * 允许交给正常循迹接弯，避免继续按旧直线回正，越过右弯。 */
            /* 已跟住中央后，短暂擦到右二时沿用上拍前进轮令。不能用
             * 右二的一拍去反向纠偏，也不把这几拍计作新的中央证据。 */
            if (adjacent && a->stripe_state && a->verifying && !expired &&
                s->raw == 8u && !a->return_near && last_l > 0 && last_r > 0 &&
                !(echo > 0 && echo <= (int16_t)OBSTACLE_BRAKE_CM)) {
                if (a->back_right_ticks < 3u) ++a->back_right_ticks;
                if (a->back_right_ticks < 3u) {
                    *left = a->last_l = last_l;
                    *right = a->last_r = last_r;
                    return 1;
                }
            } else a->back_right_ticks = 0;
            if (a->back_right_ticks >= 3u &&
                s->raw == 8u && a->heading_rad < 0.0f && a->heading_rad >= -0.35f &&
                fabsf(a->lateral_mm) <= 24.0f && !a->return_near &&
                a->forward_counts * WHEEL_CIRCUMFERENCE_MM_Q >=
                    AVOID_VERIFY_MM * ENCODER_COUNTS_PER_WHEEL_REV &&
                !(echo > 0 && echo <= (int16_t)OBSTACLE_BRAKE_CM)) {
                a->completed++;
                enter(a,AVOID_NORMAL,now);
                a->handoff_tick=now; a->handoff_guard=1;
                return 0;
            }
            if (!a->stripe_state || expired || (s->raw && !adjacent))
                    a->verifying = 0;
            }
        }
        {
        /* 里程推算的横向位置在打滑后会漂移，不能反过来否决一条真实的光电
         * 证据。回切行程已走过大半、车已经回到原线附近（|lateral|≤半条侧移）
         * 时，只要看到一簇窄线就先进入 stripe 跟随；是否真的回到原线仍由
         * 后面的中央连续确认和 original_line 决定，不会凭这一下直接交接。 */
        float front_y = a->lateral_mm + SENSOR_ROW_GAP_MM * sinf(a->heading_rad);  /* 计算并保存front_y。 */
        /* 前排探头中心在原道附近并不代表那个亮起的探头也在原道附近。
         * 尤其车身斜着返回时，左端探头可能扫到左侧平行线。先把感光点的
         * 横向偏移投影回原道坐标，再决定能否锁存本次接线。 */
        float probe = s->raw == 1u ? -30.0f : s->raw == 3u ? -22.5f :
                      s->raw == 2u ? -15.0f : s->raw == 6u ? -7.5f : 0.0f;
        float stripe_y = front_y - probe * cosf(a->heading_rad);
        uint8_t hint_bits = s->raw & 31u;  /* 计算并保存hint_bits。 */
        uint8_t hint_groups = (uint8_t)(hint_bits & (uint8_t)~(hint_bits << 1));  /* 左移到对应位再参与计算，写入hint_groups。 */
        uint8_t hint = (uint8_t)((hint_bits & (AVOID_REJOIN_MASK | 4u)) && hint_groups && !(hint_groups & (hint_groups - 1u)) &&
            !(hint_bits & (hint_bits << 1) & (hint_bits << 2)) &&
            s->error >= -100 && s->error <= 100 &&
            fabsf(front_y) <= 2.0f * AVOID_LANE_MM &&
            fabsf(a->lateral_mm) <= AVOID_SIDE_MM / 2.0f);  /* 左移到对应位再参与计算，写入hint。 */
        /* 回切角大时，过早抓住左侧平行线会沿它一直走。接近同向时，
         * 保留原来的近线提示能力。若里程推算车头已经过线、前排中央或左侧
         * 才刚看见窄线，允许先跟随，不能在此处直接宣告回线完成。 */
        /* 斜穿窄线时，可能只有两路一组依次压线。先看到右侧，随后黑线
         * 扫过中央，最后左边单独压到线。走过约 40 mm 就记录，至少 80 mm
         * 才允许用这组证据开始回正。只看见右一不算，也不在这里直接结束避障。
         * 漏一帧可保留短时记忆，实际采用时仍要有 150 ms 内的位姿更新。 */
        uint8_t sweep = 0;
        if (!a->stripe_state && !a->confirm_from_gap && a->signed_feedback == 3u &&
            a->heading_rad < -0.70f && now - a->encoder_tick <= PACE_STALE_MS / CONTROL_PERIOD_MS &&
            mm >= AVOID_SIDE_MM / 6u && hint_bits != 31u && !(hint_groups & (hint_groups - 1u))) {
            if (now - a->sweep_line_tick > 320u / CONTROL_PERIOD_MS) a->sweep_line_phase = 0;
            if (hint_bits == 16u || hint_bits == 24u || hint_bits == 8u) {
                /* 从左侧向右回切。若连最右探头仍在原道左边的容差区外，
                 * 此时扫到的是过早的候选线，不能拿它拼出完整的回线序列。 */
                float right_y = front_y - 2.0f * FRONT_PITCH_MM * cosf(a->heading_rad);
                a->sweep_line_phase = right_y <= AVOID_LANE_MM ? 1u : 0u;
                a->sweep_line_tick = now;
            } else if (a->sweep_line_phase && (hint_bits == 28u || hint_bits == 12u)) {
                a->sweep_line_phase = 3u;  /* 中央和右二压线，右一也可能仍在黑线上。 */
            } else if (a->sweep_line_phase && (hint_bits == 14u ||
                       ((hint_bits == 6u || hint_bits == 7u) && a->sweep_line_phase == 3u))) {
                /* F14 为中间三路同时见黑。另一种情况是 F12/F28 后出现 F6/F7，
                 * 即从中央右侧扫到了中央左侧。孤立的中央和左右两簇均不能替代。 */
                a->sweep_line_phase = 2;
            } else if (a->sweep_line_phase == 2u && mm >= AVOID_SIDE_MM / 3u &&
                       (hint_bits == 1u || hint_bits == 2u || hint_bits == 3u) &&
                       now - a->encoder_tick <= 150u / CONTROL_PERIOD_MS &&
                       fabsf(front_y) <= AVOID_LANE_MM + FRONT_PITCH_MM &&
                       /* 横向探头只能定位到半格，乘余弦换成垂直于原道的投影。 */
                       fabsf(stripe_y) <= AVOID_LANE_MM + FRONT_PITCH_MM +
                           0.5f * FRONT_PITCH_MM * fabsf(cosf(a->heading_rad)))
                sweep = 1;
        } else a->sweep_line_phase = 0;
        if (a->stripe_state || sweep || ((hint || ((s->raw & AVOID_REJOIN_MASK) &&
            fabsf(front_y) <= AVOID_LANE_MM)) &&
            (fabsf(a->heading_rad) < 0.70f || fabsf(stripe_y) <= AVOID_LANE_MM ||
             (hint && !a->confirm_from_gap && a->signed_feedback == 3u && stripe_y < 0.0f)))) {  /* 所列条件同时成立时。 */
            float angle=a->heading_rad;  /* 设置角度，取值为相对原道的航向角。 */
            if (!a->stripe_state) {  /* 回线候选锁存为零时。 */
                a->stripe_state=1;  /* 将回线候选锁存置为1。 */
                a->line_seen_tick=now;  /* 设置黑线已检测标志时刻，取值为当前控制拍。 */
            }
            if (s->raw & 31u) {  /* 按位检查指定信号，依据结果决定是否执行。 */
                a->line_seen_tick=now;  /* 设置黑线已检测标志时刻，取值为当前控制拍。 */
                a->seen_error=s->error;  /* 设置已检测标志误差，取值为偏差。 */
            }
            /* 左侧探头已锁存接线。黑线移到中央表示正在对正，应继续跟随。 */
            if ((s->raw == 2u || s->raw == 4u || s->raw == 6u || s->raw == 12u) &&
                    fabsf(angle) < handoff_angle &&
                    (a->confirm_from_gap || fabsf(a->lateral_mm) <= AVOID_LANE_MM)) {  /* 所列条件同时成立时。 */
                if (a->confirm_from_gap) { enter(a,AVOID_SEEK,now); return 1; }  /* 断线上接近障碍标志非零时，切换避障阶段，同时重置该段计时和里程基准，返回1。 */
                a->completed++;  /* a->completed加一。 */
                enter(a,AVOID_NORMAL,now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
                a->handoff_tick=now;  /* 设置交接时刻，取值为当前控制拍。 */
                a->handoff_guard=1;  /* 将交还循迹保护期置为1。 */
                return 0;  /* 返回0。 */
            }
            /* 细线可能恰好夹在两探头之间。先轻扫向最近的可信线位，
             * 再执行原有限时搜索，避免长时间按同一个偏置行驶。 */
            if (!a->confirm_from_gap && !s->raw && now-a->line_seen_tick > 80u/CONTROL_PERIOD_MS &&
                now-a->line_seen_tick <= 400u/CONTROL_PERIOD_MS && fabsf(angle)<0.8f) {
                /* 最后居中时，用当前航向决定补偿方向，车头已接近平行时逐渐卸力。 */
                int16_t trim = a->seen_error > 0 ? -13 : a->seen_error < 0 ? 13 :
                    angle < -AVOID_REJOIN_HANDOFF_RAD ? 13 :
                    angle > AVOID_REJOIN_HANDOFF_RAD ? -13 : (int16_t)(-72.0f * angle);
                speed = (a->verifying && !a->return_near && a->signed_feedback == 3u && fabsf(angle) < 0.45f &&
                         now-a->line_seen_tick <= 150u/CONTROL_PERIOD_MS &&
                         now-a->encoder_tick <= 150u/CONTROL_PERIOD_MS) ? 105 : 80;
                /* 从中央滑入窄白缝后，按当前车速保留弯曲方向。
                 * 车头还未回正时补偿内外轮响应差，避免在相邻探头间一直平行走。 */
                if (a->signed_feedback == 3u && !a->seen_error && !a->return_near &&
                    now - a->encoder_tick <= 150u / CONTROL_PERIOD_MS && fabsf(angle) > 0.07f) {
                    if (now-a->line_seen_tick > 150u / CONTROL_PERIOD_MS)
                        trim = angle < 0.0f ? 19 : -19;
                    turn = (int16_t)(-speed * (AVOID_TRACK_MM * 0.5f / SENSOR_ROW_GAP_MM) * sinf(angle) + trim);
                } else turn = (int16_t)(-50.0f * sinf(angle) + trim);
                break;
            }
            if (now-a->line_seen_tick > 450u/CONTROL_PERIOD_MS && fabsf(angle)<0.30f) {  /* 所列条件同时成立时。 */
                /* 同向、已锁线、反馈新鲜时，S7 到 S9 只切换验证方法。
                 * 保留真实的最后见线时间，不因切阶段而增加盲走时间。 */
                uint32_t seen = a->line_seen_tick;
                uint8_t rolling = !a->return_near && !a->confirm_from_gap &&
                    a->signed_feedback == 3u && last_l > 0 && last_r > 0 &&
                    fabsf(a->lateral_mm) <= AVOID_LANE_MM &&
                    now - a->encoder_tick <= PACE_STALE_MS / CONTROL_PERIOD_MS;
                enter(a,AVOID_SEEK,now);
                if (!rolling) return 1;
                a->settling = 0;
                a->line_seen_tick = seen;
                a->saw_candidate = 1;
                speed = 65;
                turn = (int16_t)(-65.0f * angle);
                break;
            }
            if (now-a->line_seen_tick > 700u/CONTROL_PERIOD_MS) { enter(a,AVOID_ALIGN,now); return 1; }  /* 检查经过的节拍是否满足时间限制，切换避障阶段，同时重置该段计时和里程基准，返回1。 */
            /* Rotate around the forward probe while the axle moves toward
             * the stripe. cos/sin avoid a singularity near a 90 degree entry. */
            speed=(int16_t)(110.0f*cosf(angle));  /* 计算并保存前进速度目标。 */
            turn=(int16_t)(-110.0f*(AVOID_TRACK_MM*0.5f/SENSOR_ROW_GAP_MM)*sinf(angle)
                           + STEER_SIGN*a->seen_error/3);  /* 计算并保存避障半差速。 */
            if (speed<20) speed=20;  /* 前进速度目标小于20时，设置前进速度目标，取值为20。 */
            break;  /* 退出本层循环或选择结构。 */
        }
        }
        /* 横向距离换算为沿斜边的轮程，浅角回切需要更长距离。 */
        if (mm >= fminf(AVOID_SIDE_MM + 230u,
                        AVOID_SIDE_MM / fmaxf(0.25f, sinf(inward_leg(a) + AVOID_RETURN_EXTRA_RAD)) + 100u)) {  /* 求出判断式，非零才执行分支。 */
            a->limit_check=1; a->limit_tick=now;  /* 将上限复核标志置为1，设置上限时刻，取值为当前控制拍。 */
            if (mm < AVOID_BACK_LIMIT_MM && !(s->raw & 7u) && now-a->entered <= 14000u/CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                speed=AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT;  /* 计算并保存前进速度目标。 */
                break;  /* 退出本层循环或选择结构。 */
            }
            return 1;  /* 返回1。 */
        }
        speed=AVOID_SPEED + AVOID_BACK_SPEED_INCREMENT;  /* 计算并保存前进速度目标。 */
        if (mm >= AVOID_SIDE_MM / 2u && a->lateral_mm <= 0) {  /* 所列条件同时成立时。 */
            if (!a->return_extra_active) {  /* a->return_extra_active为零时。 */
                a->return_extra_active=1; a->return_extra_started=now;  /* 将a->return_extra_active置为1，设置a->return_extra_started，取值为当前控制拍。 */
            }
            if (a->confirm_from_gap && !(s->raw & 31u) && now-a->return_extra_started >= AVOID_RETURN_EXTRA_MS / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                enter(a,AVOID_ALIGN,now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
                return 1;  /* 返回1。 */
            }
            speed=AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT;  /* 计算并保存前进速度目标。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case AVOID_SEEK:  /* 处理接线复核。 */
        {
            uint8_t bits=s->raw & 31u;  /* 计算并保存本拍黑线位。 */
            uint8_t groups=bits & (uint8_t)~(bits << 1);  /* 左移到对应位再参与计算，写入各簇黑线的起始位。 */
            uint8_t nearby=fabsf(a->lateral_mm)<=AVOID_LANE_MM;  /* 计算并保存nearby。 */
            /* 非断线绕障时，如果S7已跟到原线后短暂漏读，可用前排投影辅助对正。
             * 只有真正回到车道后，下面的里程复核才能通过。 */
            uint8_t can_align = nearby || (!a->confirm_from_gap && a->stripe_state &&
                fabsf(a->lateral_mm) <= 55.0f &&
                fabsf(a->lateral_mm + SENSOR_ROW_GAP_MM*sinf(a->heading_rad)) <= AVOID_LANE_MM);
            /* 断线旁若有平行线，前排也可能一直居中。先把当前探头反推到
             * 原道坐标系，偏出原道的线不能拿来引导车辆沿错误方向前行。 */
            float stripe = a->lateral_mm + SENSOR_ROW_GAP_MM * sinf(a->heading_rad) -
                           0.15f * s->error * cosf(a->heading_rad);
            uint8_t front = can_align && groups && !(groups & (groups - 1u)) &&
                            !(bits & (bits << 1) & (bits << 2)) &&
                            (!a->confirm_from_gap || fabsf(stripe) <= AVOID_GAP_LANE_MM);
            uint8_t aligned = front && s->error >= -50 && s->error <= 50;
            /* 连续道路上，接弯后车头会偏离原直线。只对已锁定的原道窄线
             * 放宽航向复核。断线、平行线、仅外侧见黑和旧反馈仍走严格路径。 */
            uint8_t bend_lane = !a->confirm_from_gap && a->stripe_state && nearby &&
                a->signed_feedback == 3u && now-a->encoder_tick <= PACE_STALE_MS/CONTROL_PERIOD_MS &&
                (fabsf(stripe) <= AVOID_LANE_MM ||
                 (a->rejoin == REJOIN_VERIFY && a->verifying && a->verified_mm > 0u)) &&
                fabsf(a->heading_rad) <= 0.40f;
            uint8_t verify = aligned && (in_return_lane(a) || bend_lane);
            uint8_t remembered = a->rejoin != REJOIN_FIND;  /* 计算并保存remembered。 */
            uint32_t unseen;  /* 声明unseen。 */
            if (front) {  /* 前排非零时。 */
                a->line_seen_tick=now;  /* 设置黑线已检测标志时刻，取值为当前控制拍。 */
                a->saw_candidate=1;  /* 将a->saw_candidate置为1。 */
            }
            unseen=now-a->line_seen_tick;  /* 计算并保存unseen。 */
            /* 决策表按优先级执行：中央单线验证、偏线对准、短暂漏检、
             * 最后才是按原航向寻找。宽黑和分簇不能建立新的线记忆。 */
            /* 仅已在原车道内连续验证中央窄线时，允许走完最后一段确认距离。
             * 空白、多线或超出车道立即恢复350mm限程。 */
            if (mm>=350u && !(mm<350u+AVOID_VERIFY_MM && verify &&
                a->rejoin==REJOIN_VERIFY && a->verifying)) return fail(a,a->rejoin==REJOIN_FIND ? "NO LINE" :
                                        a->rejoin==REJOIN_ALIGN ? "ALIGN LOST" : "VERIFY LOST");
            /* 已确认过中央窄线时，左二或右二仍能提供转向证据，允许保持
             * 滚动纠偏最多 400 ms。连续全白仍只允许 100 ms，不靠定时盲走。 */
            if (bend_lane && a->rejoin == REJOIN_VERIFY && a->verifying &&
                (!bits || bits == 2u || bits == 8u) &&
                unseen <= 100u / CONTROL_PERIOD_MS &&
                now - a->last_center_tick <= 400u / CONTROL_PERIOD_MS) {
                /* 短暂移到相邻一格时保持滚动，不在原地连续左右换向。
                 * 用最后一次中央命中的时间，防止侧路或全白无限续期。 */
                a->verify_blank = 1u;
                speed = AVOID_RETURN_EXTRA_SPEED;
                turn = (int16_t)(STEER_SIGN * (bits ? s->error : a->seen_error) * 55 / 100);
                break;
            }
            if (front) {  /* 前排非零时。 */
                a->seen_error=s->error;  /* 设置已检测标志误差，取值为偏差。 */
                a->seen_heading=a->heading_rad;  /* 设置已检测标志航向，取值为相对原道的航向角。 */
                a->rejoin=verify ? REJOIN_VERIFY : REJOIN_ALIGN;  /* 按条件选择两个候选值之一，写入重新接线子状态。 */
                a->acquire_missing=0;  /* 清零或复位a->acquire_missing。 */
            } else if (!nearby || bits) a->rejoin=REJOIN_FIND;  /* 前面分支未命中，任一条件成立时，设置重新接线子状态，取值为REJOIN_FIND。 */
            else if (remembered) a->rejoin=REJOIN_ALIGN;  /* 前面分支未命中，remembered非零时，设置重新接线子状态，取值为REJOIN_ALIGN。 */
            /* 进入验证前的旁线、错位与搜索行程都不能计入连续沿线里程。 */
            if (a->rejoin != REJOIN_VERIFY) {
                a->verifying = 0;
                a->forward_counts = 0;
                a->centered = 0;
            } else {
                a->last_center_tick = now;
                if (a->centered < 255u) ++a->centered;
            }
            /* 只计算双轮一起向前的距离。已锁线时走过 15 mm 就交接，
             * 不必继续沿旧航向走到弯心。其余情况保留原有 45 mm 校验。 */
            if (a->rejoin == REJOIN_VERIFY &&
                (original_line(a, s, a->forward_counts * WHEEL_CIRCUMFERENCE_MM_Q /
                               ENCODER_COUNTS_PER_WHEEL_REV) ||
                 (bend_lane && (a->verified_mm >= AVOID_VERIFY_MM / 3u ||
                  /* 白缝打断沿线里程时，另用六拍中央证据和双轮累计前进 15 mm。
                   * 只有本拍也在中央窄线上才允许交接。 */
                  (a->centered >= 6u && a->forward_counts * WHEEL_CIRCUMFERENCE_MM_Q >=
                   (AVOID_VERIFY_MM / 3u) * ENCODER_COUNTS_PER_WHEEL_REV))))) {
                    a->completed++;  /* a->completed加一。 */
                    enter(a,AVOID_NORMAL,now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
                    a->handoff_tick=now; a->handoff_guard=1;  /* 设置交接时刻，取值为当前控制拍，将交还循迹保护期置为1。 */
                    if (bend_lane) return 0;  /* 接弯当拍直接由循迹计算差速。 */
                    /* 已沿原线确认过一段行程，带着向前轮速交接给循迹，
                     * 避免先停车再从零爬升，窄线处容易卡住。 */
                    *left = *right = ARC_INNER_MIN;  /* 计算并保存左侧轮速目标。 */
                    return 1;  /* 返回1。 */
            }
            /* 见线后主动按实际黑线纠偏，不再按入段编码器航向直走。 */
            if (front) {  /* 前排非零时。 */
                turn=STEER_SIGN * s->error * 3 / 4;  /* 计算并保存避障半差速。 */
                speed=verify ? AVOID_RETURN_EXTRA_SPEED : 65;  /* 已对准时提高确认段速度。 */
                if (s->error<=-100 || s->error>=100) {  /* 任一条件成立时。 */
                    speed=0;  /* 清零或复位前进速度目标。 */
                    turn=s->error<0 ? AVOID_PIVOT_SPEED : -AVOID_PIVOT_SPEED;  /* 设置避障半差速，取值为按条件选择两个候选值之一。 */
                }
            } else if (a->rejoin==REJOIN_ALIGN && remembered) {  /* 前面分支未命中，所列条件同时成立时。 */
                /* 已接触黑线又丢失时禁止斜着继续直冲。 */
                /* 短暂扫过窄线时先反向找回，超过150ms就按里程航向
                 * 低速接近。全段仍受350mm和超时保护。 */
                float remaining = a->seen_heading - a->heading_rad -
                                  a->seen_error * 0.15f / SENSOR_ROW_GAP_MM;  /* 计算并保存remaining。 */
                if (++a->acquire_missing < 15u && fabsf(remaining)>0.02f)  /* 所列条件同时成立时。 */
                    turn=remaining>0 ? 90 : -90;  /* 设置避障半差速，取值为按条件选择两个候选值之一。 */
                else a->rejoin=REJOIN_FIND;  /* 前面分支未命中，设置重新接线子状态，取值为REJOIN_FIND。 */
            } else {  /* 前面分支未命中。 */
                speed=65;  /* 设置前进速度目标，取值为65。 */
                turn=(int16_t)(-a->lateral_mm-120.0f*a->heading_rad);  /* 计算并保存避障半差速。 */
                if (turn>35) turn=35;  /* 避障半差速超过35时，设置避障半差速，取值为35。 */
                if (turn< -35) turn=-35;  /* 求出判断式，非零才执行分支，计算并保存避障半差速。 */
            }
            /* 边滚动边回正时用里程航向抑制摆动。原地对线仍由实际探头决定。 */
            /* 一旦失去可信线位，限制主动前进时间，改为左右原地扫线。
             * 已确认的断线路段在首次见线前保留有限接近行程。 */
            if (!front && !a->saw_candidate && a->confirm_from_gap && mm<165u)  /* 所列条件同时成立时。 */
                a->line_seen_tick=now;  /* 设置黑线已检测标志时刻，取值为当前控制拍。 */
            else if (!front && unseen >= ((a->stripe_state && !a->confirm_from_gap &&
                a->signed_feedback == 3u && nearby) ? 550u : 450u)/CONTROL_PERIOD_MS) {  /* 前面分支未命中，所列条件同时成立时。 */
                if (unseen>=1500u/CONTROL_PERIOD_MS) return fail(a,"NO LINE");  /* 求出判断式，非零才执行分支，记录"NO LINE"并退出本次避障处理。 */
                speed=0;  /* 清零或复位前进速度目标。 */
                turn=(unseen<800u/CONTROL_PERIOD_MS ? AVOID_SEEK_SCAN_TURN : -AVOID_SEEK_SCAN_TURN);  /* 按条件选择两个候选值之一，写入避障半差速。 */
                if (a->seen_error>0) turn=-turn;  /* 已检测标志误差超过0时，计算并保存避障半差速。 */
            }
            if (speed && nearby && front)  /* 所列条件同时成立时。 */
                turn -= (int16_t)(60.0f * a->heading_rad);  /* 避障半差速扣除右侧量。 */
            if (speed && turn>90) turn=90;  /* 所列条件同时成立时，设置避障半差速，取值为90。 */
            if (speed && turn< -90) turn=-90;  /* 所列条件同时成立时，计算并保存避障半差速。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    default:  /* 处理未列出的取值。 */
        return fail(a, "STATE");  /* 记录"STATE"并退出本次避障处理。 */
    }
    if (speed && echo > 0 && echo <= (int16_t)OBSTACLE_BRAKE_CM) {  /* 所列条件同时成立时。 */
        return fail(a, "BLOCKED");  /* 记录"BLOCKED"并退出本次避障处理。 */
    }
    if (a->state != AVOID_BACK && a->state != AVOID_SEEK && a->state != AVOID_GAP_APPROACH && mm >= goal) {  /* 所列条件同时成立时。 */
        if (a->state == AVOID_OFFSET) {  /* 运行阶段等于左侧移出时。 */
            /* 前方近障已在上面检查。斜向直行交接时保留本拍的前进指令。 */
            *left = *right = speed;  /* 计算并保存左侧轮速目标。 */
        }
        enter(a, (avoid_state_t)(a->state + 1), now);  /* 切换避障阶段，同时重置该段计时和里程基准。 */
        return 1;  /* 返回1。 */
    }
    if (!speed && a->state != AVOID_SEEK) {  /* 所列条件同时成立时。 */
        /* 末段仍按行程减速；中途停住也可助力。恢复行程后立即撤销助力。 */
        if (a->state != AVOID_PARALLEL && a->state != AVOID_INWARD && a->state != AVOID_ALIGN &&
            now - a->progressed >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS &&
            now - a->encoder_tick <= 100u / CONTROL_PERIOD_MS)  /* 所列条件同时成立时。 */
            turn = turn > 0 ? AVOID_PIVOT_ASSIST : -AVOID_PIVOT_ASSIST;  /* 设置避障半差速，取值为按条件选择两个候选值之一。 */
        else if (mm + 25u >= goal) turn = (turn > 0 ? 1 : -1) * (AVOID_PIVOT_SPEED * 4 / 5);  /* 前面分支未命中，求出判断式，非零才执行分支，按条件选择两个候选值之一，写入避障半差速。 */
    }
    /* 接近目标角度时按剩余角度减小差速，预留电机减速距离。 */
    /* 左轮已经报告过反向脉冲，按还差的角度收速，避免到位时从高转速骤停。
     * 没有方向证据或有一侧受阻时保留原来的起转、助力和故障逻辑。 */
    if (a->state == AVOID_LEFT && (a->signed_feedback & 1u) && turn > 0 &&
        turn <= AVOID_PIVOT_SPEED && a->leg_angle > a->heading_rad) {
        float remain = a->leg_angle - a->heading_rad;
        if (remain < 0.40f) turn = (int16_t)(45.0f + 140.0f * remain);
    }
    if (!speed && a->signed_feedback == 3u &&
        (a->state == AVOID_PARALLEL || a->state == AVOID_INWARD)) {
        float remain = a->heading_rad;  /* S4 的目标是与原道平行。 */
        if (a->state == AVOID_INWARD) remain += inward_leg(a) + AVOID_RETURN_EXTRA_RAD;
        if (remain > 0.0f && remain < 0.40f)
            turn = (int16_t)(-45.0f - 150.0f * remain);  /* 仍向右转，只减小最后一段的角速度。 */
    }
    /* 航向随新编码器帧阶梯更新。正常原地转向时，把中等幅度的收速拆到两拍。
     * 目标已到、故障或刹车会在前面直接返回。大幅收速、受阻助力、换向、近障
     * 也不插值，防止继续朝旧方向多转。这里 last_r 等于上拍的有符号半差速。 */
    if (!speed && last_l == -last_r && !a->return_near && a->signed_feedback &&
        (a->state == AVOID_LEFT || a->state == AVOID_PARALLEL || a->state == AVOID_INWARD) &&
        last_r >= -AVOID_PIVOT_SPEED && last_r <= AVOID_PIVOT_SPEED && last_r * turn > 0) {
        int16_t drop = turn > 0 ? last_r - turn : turn - last_r;
        if (drop > 8 && drop <= 16) turn = (last_r + turn) / 2;
    }
    /* 直行时左轮行程偏大就略减左轮、加右轮，限制无线段的航向漂移。 */
    if (speed && !(a->state==AVOID_BACK && a->stripe_state) && a->state != AVOID_SEEK && a->state != AVOID_PARALLEL) {  /* 所列条件同时成立时。 */
        turn = (int16_t)(((int32_t)dl - (int32_t)dr) / 12);  /* 计算并保存避障半差速。 */
        /* 旁通开始时两轮虽已同速，车头仍可能带着前一段的右转惯性。
         * 相对里程只能修正新偏差，需另用累计航向消除原有偏角。 */
        if (a->state == AVOID_BYPASS && a->signed_feedback == 3u)
            turn -= (int16_t)(a->heading_rad * 100.0f);
        if (turn > 18) turn = 18;  /* 避障半差速超过18时，设置避障半差速，取值为18。 */
        if (turn < -18) turn = -18;  /* 求出判断式，非零才执行分支，计算并保存避障半差速。 */
    }
    /* 中央或左侧见线后优先按实测线位纠偏，不再跟随入射航向。 */
    if (a->state == AVOID_BACK && speed && !a->stripe_state && !a->confirm_from_gap &&
        !a->limit_check && !a->return_near && !(s->raw & 7u) &&
        mm >= AVOID_BACK_TRIM_MM && a->heading_rad < -0.5f) {  /* 所列条件同时成立时。 */
        /* 保持 S6 转好的方向，去掉斜行中途的额外右扭。 */
        if (a->signed_feedback == 3u && now - a->encoder_tick <= PACE_STALE_MS / CONTROL_PERIOD_MS) {
            float remaining = a->heading_rad + inward_leg(a) + AVOID_RETURN_EXTRA_RAD;
            turn = (int16_t)(-remaining * 100.0f);
            if (turn < -18) turn = -18;
            if (turn > 18) turn = 18;
        }
    }
    /* 把本段计划的前进和转向分给两个车侧。
     * 指针前的 * 表示把结果写回主程序提供的变量。 */
    /* 转角由左右编码器差决定；前向净空变小时同比减小轮令，
     * 保留曲率。两次超声回波之间保留读数，避免逐拍忽快忽慢。 */
    if (a->return_near && (now-a->return_echo_tick)*CONTROL_PERIOD_MS <= 200u) {  /* 所列条件同时成立时。 */
        speed = speed*4/5; turn = turn*4/5;  /* 计算并保存前进速度目标，计算并保存避障半差速。 */
    }
    /* 前排已锁定窄线时，按同一比例提高速度和差速，保持沿线回正的曲率。
     * 低速底盘最多补偿 33%，速度较高时逐渐降低，避免一次取样跨过窄线。 */
    if (a->state == AVOID_BACK && a->stripe_state && !a->limit_check &&
        !a->confirm_from_gap && !a->return_near && a->signed_feedback == 3u &&
        a->drive_gain && speed > 0 && now - a->encoder_tick <= 150u / CONTROL_PERIOD_MS) {
        if (s->raw == 2u || s->raw == 4u || s->raw == 6u || s->raw == 8u || s->raw == 12u) {
            int16_t pct = a->drive_gain <= PACE_AVOID_GAIN ? 133 :
                a->drive_gain >= 850u ? 100 : 133 - (int16_t)((a->drive_gain - PACE_AVOID_GAIN) * 33u / 350u);
            speed = (int16_t)((int32_t)speed * pct / 100);
            turn = (int16_t)((int32_t)turn * pct / 100);
        }
    }
    *left = speed - turn;  /* 计算并保存左侧轮速目标。 */
    *right = speed + turn;  /* 计算并保存右侧轮速目标。 */
    /* 只有新鲜回包显示某侧持续不动才为该侧助力。先算助力、再平滑，
     * 防止 S7 的助力突然跳过斜坡。零速故障在到达这里之前已直接返回。 */
    if ((avoid_can_wait_encoder(a->state) ||
        a->state == AVOID_BACK || a->state == AVOID_ALIGN) &&
        now-a->encoder_tick <= 100u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
        int16_t assist = a->state == AVOID_LEFT ? AVOID_PIVOT_ASSIST : AVOID_RETURN_ASSIST;  /* 设置助力，取值为按条件选择两个候选值之一。 */
        if ((watched & 1u) && now-a->moved_l >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS)  /* 所列条件同时成立时。 */
            *left = *left < 0 ? -assist : assist;  /* 设置左侧轮速目标，取值为按条件选择两个候选值之一。 */
        if ((watched & 2u) && now-a->moved_r >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS)  /* 所列条件同时成立时。 */
            *right = *right < 0 ? -assist : assist;  /* 设置右侧轮速目标，取值为按条件选择两个候选值之一。 */
    }
    /* S4 先收掉直行量，再从零建立等大反向轮令，避免斜行与原地转向混合。 */
    if (a->state == AVOID_PARALLEL && a->side_clear && last_l + last_r > 0 &&
        last_l >= 0 && last_r >= 0) {
        int16_t mean = (last_l + last_r) / 2;
        *left = *right = mean > 16 ? mean - 16 : 0;
    } else if ((last_l || last_r) && !a->return_near &&
               a->state == AVOID_BACK && (a->stripe_state || a->signed_feedback == 3u) &&
               !a->limit_check && !a->confirm_from_gap) {
        /* S7 换向时限制单拍轮速突变，保护停车不经过这里。 */
        const int16_t step = 10;
        int16_t dl_cmd = *left - last_l, dr_cmd = *right - last_r;  /* 计算并保存dl_cmd。 */
        int16_t peak = dl_cmd < 0 ? -dl_cmd : dl_cmd;  /* 设置peak，取值为按条件选择两个候选值之一。 */
        if (dr_cmd > peak) peak = dr_cmd;  /* dr_cmd超过peak时，设置peak，取值为dr_cmd。 */
        if (-dr_cmd > peak) peak = -dr_cmd;  /* 求出判断式，非零才执行分支，计算并保存peak。 */
        if (peak > step) {  /* peak超过步长时。 */
            *left = last_l + dl_cmd * step / peak;  /* 计算并保存左侧轮速目标。 */
            *right = last_r + dr_cmd * step / peak;  /* 计算并保存右侧轮速目标。 */
        }
    }
    a->last_l = *left;  /* 计算并保存上次左。 */
    a->last_r = *right;  /* 计算并保存上次右。 */
    a->watched = ((*left >= 40 || *left <= -40) ? 1u : 0u) |
                 ((*right >= 40 || *right <= -40) ? 2u : 0u);  /* 按条件选择两个候选值之一，写入a->watched。 */
    a->sign_l = *left >= 0 ? 1 : -1;  /* 设置方向符号左，取值为按条件选择两个候选值之一。 */
    a->sign_r = *right >= 0 ? 1 : -1;  /* 设置方向符号右，取值为按条件选择两个候选值之一。 */
    return 1;  /* 返回1。 */
}

