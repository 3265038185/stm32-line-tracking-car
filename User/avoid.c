/* 四个普通橡胶轮：向左平移一条车宽需要先转向，再向前走。
 * 每个拐角都停稳并重取编码器起点，减少惯性对下一段的影响。 */
/* 初学者导读
 * 进入一个阶段时，enter 建立新的计时和编码器参考点。跟踪故障应从 failed_stage 开始，再看本阶段的回波、左右轮增量与前排位图。左转角按两轮行程差估算；舵机角度只说明探头指向。
 */
#include "avoid.h"
#include "at8236.h"
#include "car_config.h"
#include "ultrasonic.h"
#include <string.h>
#include <math.h>

/* a 指向这辆车的避障记录。
 * 清零后枚举值 0 对应 AVOID_NORMAL，即正常循迹、等待障碍。 */
uint8_t avoid_can_wait_encoder(avoid_state_t state)
{
    return state == AVOID_LEFT || state == AVOID_OFFSET ||
           state == AVOID_PARALLEL || state == AVOID_BYPASS || state == AVOID_INWARD;
}

void avoid_init(avoid_t *a)
{
    memset(a, 0, sizeof(*a));
    a->side_cm = -1;
    a->sweep_cycle_min_cm = -1;
    a->leg_angle=AVOID_LEG_MAX_RAD;
}

/* 进入一个新动作。
 * next 是下一阶段，now 是当前节拍。
 * 把本段的计时和进展记录重新起算，completed 等整趟数据继续保留。 */
static void enter(avoid_t *a, avoid_state_t next, uint32_t now)
{
    /* S3结束后仍向左前行，S4只增加航向修正，可以沿用当前运动方向。 */
    a->settling = next >= AVOID_LEFT && next <= AVOID_SEEK &&
                  !(a->state == AVOID_OFFSET && next == AVOID_PARALLEL);
    if (next >= AVOID_LEFT && next <= AVOID_SEEK) {
        a->start_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);
        a->start_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);
    }
    a->state = next;
#if SERVO_ENABLE && SERVO_AVOID_LOOK_ENABLE
    /* 左前绕出与旁通阶段连续向右扫，其余阶段回正前。 */
    if (next == AVOID_PARALLEL || next == AVOID_BYPASS)
        servo_sweep_begin(now);
    else
        servo_sweep_stop(now);
#endif
    if (next == AVOID_PARALLEL) {
        a->side_clear = 0;
    }
    a->entered = a->progressed = now;
    a->limit_check=a->limit_center_ticks=0;
    a->jump_frames = 0;
    a->watched = 0;
    a->bypass_braked = 0;
    a->return_near = 0;
    a->centered = 0;
    a->return_extra_active = 0;
    a->rejoin = REJOIN_FIND;
    a->acquire_missing = 0;
    a->forward_counts = 0;
    a->line_seen_tick = now;
    a->saw_candidate = 0;
    a->seen_error=0;
    a->verifying = 0;
    a->side_cm = -1;
    a->await_side_scan = 0;
    a->sweep_cycle_done = 0;
    if (next != AVOID_BYPASS) a->sweep_cycle_min_cm = -1;
    a->encoder_frame = at8236_encoder_frame();
    a->encoder_tick = now;
    a->stage_requests = at8236_requests();
    a->stage_frames = at8236_encoder_frame();
    a->stage_bytes = at8236_rx_bytes();
    a->stage_errors = at8236_rx_errors();
}

/* 调用处已把左右目标置零。保留现场，即使随后关闭驱动板仍可查询。 */
static uint8_t fail(avoid_t *a, const char *reason)
{
#if SERVO_ENABLE && SERVO_AVOID_LOOK_ENABLE
    servo_set_angle(SERVO_FRONT_DEG);
#endif
    a->failed_stage = a->state;
    a->failure = reason;
    a->state = AVOID_FAILED;
    return 1;
}

/* 各电机编码器反馈极性可能不同，按相对起点的行程绝对值换算。
 * 使用无符号差，累计编码器跨越32位边界时仍可处理。 */
static uint32_t pulses_from(uint32_t start, uint32_t current)
{
    uint32_t delta = current - start;
    return delta > 0x7fffffffu ? 0u - delta : delta;
}

/* 第一次接管时，把车身当下的方向当作原线方向，横向位置定为零。
 * 保存左右编码器读数，下一帧才能计算这段时间各走了多远。 */
static void remember_lane(avoid_t *a)
{
    a->pose_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);
    a->pose_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);
    a->lateral_mm = a->heading_rad = 0;
    a->sign_l = a->sign_r = 1;
}

/* 编码器极性取决于接线。绕障各段的行走方向已知，用上拍轮令的正负
 * 给行程加方向。转角按左右轮行程差计算，横向位移按这一小段的中间航向积分。 */
static void update_pose(avoid_t *a, uint32_t l, uint32_t r)
{
    const float mm_per_count = (float)WHEEL_CIRCUMFERENCE_MM_Q / ENCODER_COUNTS_PER_WHEEL_REV;
    float dl = a->sign_l * mm_per_count * pulses_from(a->pose_l, l);
    float dr = a->sign_r * mm_per_count * pulses_from(a->pose_r, r);
    float angle = (dr - dl) / AVOID_TRACK_MM;
    a->lateral_mm += (dl + dr) * 0.5f * sinf(a->heading_rad + angle * 0.5f);
    a->heading_rad += angle;
    a->pose_l = l;
    a->pose_r = r;
}

/* 光电探头只能看到黑白。先用里程限制可接受的位置与朝向，再用沿线
 * 行程确认连续性。宽黑、分簇、偏在外侧，或车仍在原地，都不能完成回线。 */
static uint8_t in_return_lane(const avoid_t *a)
{
    float front_y = a->lateral_mm + SENSOR_ROW_GAP_MM * sinf(a->heading_rad);
    return fabsf(a->heading_rad) <= 0.18f && fabsf(a->lateral_mm) <= AVOID_LANE_MM &&
           fabsf(front_y) <= AVOID_LANE_MM;
}

/* s 是前排本拍的判线结果，mm 是本段已走的毫米数。
 * 返回 1 表示位置、朝向和连续行程均满足回线条件，此时才允许交还循迹控制。
 * 里程推算只是"应该在哪"的估计；打滑会让它漂移，所以当光电已经连续确认
 * 一条窄线时，用更长的沿线行程替代横向位置预算，而不是一票否决。 */
static uint8_t original_line(avoid_t *a, const sensor_t *s, uint32_t mm)
{
    uint8_t center = s->raw == 4u || s->raw == 6u || s->raw == 12u;
    uint8_t lane = (uint8_t)(in_return_lane(a) &&
                             !(a->confirm_from_gap && fabsf(a->lateral_mm) > 22.0f));
    /* 回线以中排为可选、前排五路为主：中排没接/没居中时不再一票否决。 */
    if (!center) {
        /* 中排有线时允许前排短暂落进探头间隙。空白路程不累计。 */
        if (s->raw || a->state==AVOID_SEEK || !mid_valid || mm - a->last_seen_mm > 8u) a->verifying = 0;
        a->verify_blank = 1;
        return 0;
    }
    if (!a->verifying) {
        a->verified_mm = a->paired_mm = 0;
    } else if (!a->verify_blank && mm >= a->last_seen_mm) {
        a->verified_mm += mm - a->last_seen_mm;
        if (a->state!=AVOID_SEEK && mid_valid) a->paired_mm += mm - a->last_seen_mm;
    }
    a->verifying = 1;
    a->verify_blank = 0;
    a->last_seen_mm = mm;
    if (lane) {
        if (a->state==AVOID_SEEK) return a->verified_mm >= AVOID_VERIFY_MM;
        return a->paired_mm >= AVOID_VERIFY_MM || a->verified_mm >= SENSOR_ROW_GAP_MM;
    }
    /* 预算位置不在允许范围内时，只有"两排都在这条窄线上连续走完一个两排
     * 间距"这种强证据才交接（横向位置预算漂移时仍能回到原线）。
     * 单排证据不足以区分原线和旁边的平行线，因此不放宽。 */
    if (a->state==AVOID_SEEK) return 0;
    return (uint8_t)(a->paired_mm >= SENSOR_ROW_GAP_MM && a->verified_mm >= SENSOR_ROW_GAP_MM);
}

/* 主循环每拍询问避障是否接管。
 * eligible 表示当前路线允许启动避障；
 * 已启动后本函数自己管理阶段。
 * 返回 1 时调用者使用 *left 和 *right，包括要求两侧停车的情况。 */
/* now 是累计控制拍，echo 是本拍可用的测距结果，eligible 是调用者对当前路线是否适合发起绕障的判断。left/right 是输出指针，返回1时由本模块决定本拍左右轮动作。 */
uint8_t avoid_step(avoid_t *a, uint32_t now, int16_t echo, uint8_t eligible,
                   const sensor_t *s, int16_t *left, int16_t *right)
{
    uint32_t l, r, dl, dr, pulses, mm, goal;
    uint32_t frame;
    int16_t turn = 0, speed = 0;
    float previous_heading = a->heading_rad;
    int16_t last_l = a->last_l, last_r = a->last_r;
    uint8_t watched = a->watched, stalled_l, stalled_r;
    uint8_t near = echo > 0 && echo <= (int16_t)OBSTACLE_STOP_CM;
    /* 提前返回的停车拍不参加下一拍的堵转判断。 */
    a->watched = 0;
    a->last_l = a->last_r = 0;
    if (a->state != AVOID_FAILED) {
        a->diagnostic_age_ms = (now - a->entered) * CONTROL_PERIOD_MS;
        a->diagnostic_front = s->raw & 31u;
    }

    if (a->state == AVOID_NORMAL) {
        /* 交接后短暂留给循迹稳定方向；紧急近障仍走下面的保护。 */
        if (a->handoff_guard) {
            uint32_t age = now - a->handoff_tick;
            if (age >= AVOID_HANDOFF_MS / CONTROL_PERIOD_MS) a->handoff_guard=0;
            /* 只延长循迹过渡；150ms后照常响应下一个前方障碍。 */
            else if (age < 150u / CONTROL_PERIOD_MS &&
                     !(echo > 0 && echo <= OBSTACLE_BRAKE_CM)) return 0;
        }

        /* 正前出现障碍后由双回波确认统一接管，首个转向固定向左。
         * 探头恰好偏向右侧时也不能在这里发出独立的向右轮令。 */
        if (near) eligible = 1;
        if (!AVOID_ENABLE || !eligible) { a->ahead = a->centered = 0; return 0; }
        if (echo >= 0) {
            a->ahead = echo > 0 && echo <= (int16_t)AVOID_AHEAD_CM;
            a->ahead_tick = now;
        }
        /* 区域C可能在接近障碍时断线。只有入段时已对准直线且有
         * 近期前方障碍回波，才允许短距离沿原航向接近。 */
        /* 前排比中排早约120mm离开黑线。最近居中且已有前方回波时，
         * 中排两只内探头同时压线可提前接管；仅一只亮时可能正在纠偏。 */
        if (!near && s->lost && (!mid_mask || (mid_mask == 6u && mid_valid)) && a->ahead &&
            now - a->ahead_tick < 150u / CONTROL_PERIOD_MS) {
            if (++a->centered >= (uint8_t)AVOID_GAP_CONFIRM_TICKS) {
                enter(a, AVOID_GAP_APPROACH, now);
                remember_lane(a);
                a->gap_started = now;
                /* 车头已经朝前，仅切换到低速直行；在远处断线上不先停车等候。 */
                a->start_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);
                a->start_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);
                *left = *right = 95;
                return 1;
            }
        } else a->centered = 0;
        if (!near) return 0;
    }
    /* 进入无线段后，孤立近回波只允许暂停确认，不能重新获得一整段
     * 盲行时间。起点与距离上限同样跨确认保留。 */
    if ((a->state == AVOID_GAP_APPROACH ||
        (a->state == AVOID_CONFIRM && a->confirm_from_gap)) &&
        now - a->gap_started > 14000u / CONTROL_PERIOD_MS) {
        *left = *right = 0;
        return fail(a, "TIMEOUT");
    }
    if ((a->state == AVOID_NORMAL || a->state == AVOID_GAP_APPROACH) && near) {
        a->confirm_from_gap = a->state == AVOID_GAP_APPROACH;
        if (a->state == AVOID_NORMAL) remember_lane(a);
        a->ahead = 0;
        a->stripe_state = 0;
        enter(a, AVOID_CONFIRM, now);
        /* 正常接近时先慢行一个测距周期，避免偶发回波造成点刹。 */
        a->brake_confirm = echo <= OBSTACLE_BRAKE_CM;
        *left = *right = a->brake_confirm ? 0 : AVOID_CONFIRM_SPEED;
        return 1;
    }
    *left = *right = 0;
    if (a->state == AVOID_FAILED) return 1;
    if (a->state == AVOID_CONFIRM) {
        if (near) {
            /* 让平行直行段的中点对准障碍中心。起绕越远，斜边就越向前，
             * 避免走完半车长后仍在障碍后方就开始回切。两条斜边用同一角度。 */
            float advance=echo*10.0f+AVOID_SONAR_AHEAD_MM+AVOID_OBJECT_MM*0.5f
                          -AVOID_HALF_BODY_MM*0.5f;
            /* 角度相对起绕前的原道方向。左转和右转共用这个值，
             * 避免远距离测距让斜边过于平缓；实际转够仍由编码器判断。 */
            a->leg_angle=fmaxf(AVOID_LEG_MIN_RAD,
                               fminf(AVOID_LEG_MAX_RAD,atan2f(AVOID_SIDE_MM,advance)));
            enter(a, AVOID_LEFT, now);
        } else if (echo > (int16_t)(OBSTACLE_STOP_CM + 5u) ||
                   now - a->entered > 350u / CONTROL_PERIOD_MS) {
            /* 只有明确变远或超时才撤销确认。0 或无新结果时继续慢行等待，
             * 避免一次漏检就把接近中的障碍放过去。 */
            enter(a, a->confirm_from_gap ? AVOID_GAP_APPROACH : AVOID_NORMAL, now);
            if (a->confirm_from_gap && echo > 0 && echo <= (int16_t)AVOID_AHEAD_CM) a->ahead_tick = now;
            if (echo > (int16_t)OBSTACLE_STOP_CM && !a->brake_confirm) *left = *right = AVOID_CONFIRM_SPEED;
        } else if (now - a->entered <= 80u / CONTROL_PERIOD_MS && !a->brake_confirm) {
            *left = *right = AVOID_CONFIRM_SPEED;
        }
        return 1;
    }

    /* 右转、横穿和回正都要确认云台已看向车头。测得近障时先于
     * 里程达标、见线交接等提前返回处理，防止被下一阶段覆盖。 */
    if (a->state == AVOID_INWARD || a->state == AVOID_BACK ||
        a->state == AVOID_ALIGN || a->state == AVOID_SEEK) {
        if (!servo_at_front()) {
            if ((now-a->entered)*CONTROL_PERIOD_MS >= 900u) return fail(a,"SONAR AIM");
            return 1;
        }
        if (echo > 0 && echo <= OBSTACLE_BRAKE_CM) return fail(a,"BLOCKED");
        if (echo >= 0) {
            a->return_near = echo > 0 && echo <= OBSTACLE_STOP_CM;
            a->return_echo_tick = now;
        }
    }
    if (a->state == AVOID_LEFT && echo >= 0) {
        a->return_near = echo > 0 && echo <= OBSTACLE_BRAKE_CM;
        a->return_echo_tick = now;
    }
    l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);
    r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);
    frame = at8236_encoder_frame();
    /* Compare successive samples, including during the settling interval.
     * Hold both motors while waiting for confirmation. Never integrate a rejected sample. */
    if (pulses_from(a->pose_l,l) > ENCODER_COUNTS_PER_WHEEL_REV * 10u ||
        pulses_from(a->pose_r,r) > ENCODER_COUNTS_PER_WHEEL_REV * 10u) {
        if (frame != a->encoder_frame) {
            a->encoder_frame=frame;
            a->jump_l=l; a->jump_r=r;
            if (++a->jump_frames >= 3u) return fail(a,"ENC JUMP");
        }
        if (now-a->encoder_tick > (avoid_can_wait_encoder(a->state) ? ENCODER_RETRY_LIMIT_MS : AVOID_ENCODER_TIMEOUT_MS)/CONTROL_PERIOD_MS) return fail(a,"NO ENC");
        return 1;
    }
    if (frame != a->encoder_frame) {
        a->jump_frames=0;
        if (((a->state == AVOID_SEEK && a->rejoin == REJOIN_VERIFY) ||
             (a->state == AVOID_BACK && a->verifying && (s->raw & 4u))) &&
            a->sign_l > 0 && a->sign_r > 0 && watched == 3u) {
            uint32_t fl = pulses_from(a->pose_l,l), fr = pulses_from(a->pose_r,r);
            a->forward_counts += fl < fr ? fl : fr;
        }
        if (a->state == AVOID_LEFT && a->settling) {
            /* 停车后重取轮计数；第一帧可能还包含触发前循迹的差速。 */
            a->pose_l = l;
            a->pose_r = r;
        } else update_pose(a, l, r);
        a->encoder_frame = frame;
        a->encoder_tick = now;
    }
    if (a->settling) {
        /* 停稳后，两排看到同一条单线时可估计入弯前的微小偏角。
         * 传感器误差100约为一个前排探头间距，按15mm初估。 */
        if (a->state == AVOID_LEFT && mid_valid &&
            (s->raw == 1u || s->raw == 2u || s->raw == 4u || s->raw == 6u ||
             s->raw == 8u || s->raw == 12u || s->raw == 16u)) {
            a->lateral_mm = mid_error * 0.15f;
            a->heading_rad = (s->error - mid_error) * 0.15f / SENSOR_ROW_GAP_MM;
        }
        a->start_l = l;
        a->start_r = r;
        a->progressed = now;
        /* 至少留40ms给车轮换向。此后有新帧就以本帧为起点开始发力；
         * 编码器查询较慢时沿用原有200ms上限，掉帧仍由后面的保护处理。 */
        if (now-a->entered < 40u/CONTROL_PERIOD_MS ||
            (a->encoder_tick != now && now-a->entered < AVOID_PHASE_SETTLE_MS/CONTROL_PERIOD_MS))
            return 1;
        /* S6：舵机从侧面回正后，先拿到本阶段的新累计帧再转动。
         * 不能把进入阶段时写入的时间当成已经收到编码器回包。 */
        if (a->state == AVOID_INWARD && a->encoder_tick != now) {
            if (now - a->encoder_tick >= ENCODER_RETRY_LIMIT_MS / CONTROL_PERIOD_MS)
                return fail(a, "NO ENC");
            return 1;
        }
        a->settling = 0;
    }
    /* 以本段起点为参照分别求左右轮走过的脉冲数。
     * 比如左轮走了 100 个、右轮只走 60 个，这段只按 60 个计进度，避免一侧空转把动作提前结束。 */
    dl = pulses_from(a->start_l, l);
    dr = pulses_from(a->start_r, r);
    pulses = dl < dr ? dl : dr; /* 两侧都须实际走到；一侧堵转不能靠另一侧跳段 */

    /* S7 横穿时，右一、右二单独或同时见黑都不表示已到原道中央。
     * 即使前一拍曾闪过中央，也丢弃那次候选，继续沿当前斜向接近。
     * 此处先于限程复核和编码器掉帧处理，三条路径使用同一判据。 */
    if (a->state == AVOID_BACK && s->raw && !(s->raw & 7u)) {
        a->stripe_state = 0;
        a->verifying = 0;
        a->forward_counts = 0;
        a->centered = a->limit_center_ticks = 0;
    }
    if (now - a->entered > 14000u / CONTROL_PERIOD_MS) {
        if (a->state!=AVOID_BACK) return fail(a,"TIMEOUT");
        if (!a->limit_check) { a->limit_check=1; a->limit_tick=now; }
    }
    /* S7 回切：编码器停更时不用旧航向。先等轮计数恢复；如果前排
     * 左两路已经接线，允许短时间用光电低速纠偏，由前、中两排确认回正。 */
    if (a->state == AVOID_BACK &&
        now-a->encoder_tick > AVOID_ENCODER_TIMEOUT_MS/CONTROL_PERIOD_MS) {
        uint8_t bits=s->raw & 31u;
        uint8_t groups=bits & (uint8_t)~(bits<<1);
        uint8_t narrow=groups && !(groups & (groups-1u)) &&
                       !(bits & (bits<<1) & (bits<<2));
        a->verifying=0; /* 编码器暂停期间不累计弯道确认行程。 */
        if (now-a->encoder_tick >= 1600u/CONTROL_PERIOD_MS) return fail(a,"NO ENC");
        if (echo>0 && echo<=OBSTACLE_BRAKE_CM) return fail(a,"BLOCKED");
        /* 黑线可以直接落在中央，不一定先扫过左侧。只接受一簇窄线，
         * 右侧单独压线和全黑路口都不会触发。 */
        if (narrow && (bits & (AVOID_REJOIN_MASK | 4u))) a->stripe_state=1;
        if (a->stripe_state && narrow && (!a->confirm_from_gap || (bits & 4u))) {
            int16_t correction=(int16_t)(STEER_SIGN*s->error/4);
            if (bits & 4u) {
                /* 中排也居中时三拍即可；只有前排时连续八拍确认。
                 * 相邻两探头同时见黑也能跟随，但丢掉中央就重新计数。 */
                if (++a->centered >= 4u) {
                    a->completed++;
                    enter(a,AVOID_NORMAL,now);
                    a->handoff_tick=now; a->handoff_guard=1;
                    return 0;
                }
            } else a->centered=0;
            *left=65-correction; *right=65+correction;
            a->sign_l=a->sign_r=1;
        } else a->centered=0;
        return 1;
    }
    if (a->state==AVOID_BACK) a->centered=0; /* 新帧已恢复，结束掉帧确认窗口。 */
    /* 暂停时左右轮输出保持函数入口的零值。保留上一次方向符号，
     * 用下一帧的累计差值补算停轮前的转角，不重置航向。 */
    if ((a->state == AVOID_INWARD && now-a->encoder_tick >= INWARD_PAUSE_MS / CONTROL_PERIOD_MS) ||
        now - a->encoder_tick > AVOID_ENCODER_TIMEOUT_MS / CONTROL_PERIOD_MS) {
        /* S2 至 S6 先停轮等新累计帧。等帧期间保留里程和航向，恢复后继续当前动作。 */
        if (avoid_can_wait_encoder(a->state) && now - a->encoder_tick < ENCODER_RETRY_LIMIT_MS / CONTROL_PERIOD_MS) {
            a->progressed = now;
            return 1;
        }
        return fail(a, "NO ENC");
    }
    /* 行程仍用于判断是否转够90度。堵转则只看近期有没有实际转动，
     * 即使回正时反转、或另一侧已经多走一段，也能正确判断。 */
    if (!(watched & 1u) || pulses_from(a->mark_l,l) >= 7u) {
        a->mark_l=l; a->moved_l=now;
    }
    if (!(watched & 2u) || pulses_from(a->mark_r,r) >= 7u) {
        a->mark_r=r; a->moved_r=now;
    }
    stalled_l = now - a->moved_l > TURN_STALL_STOP_MS / CONTROL_PERIOD_MS;
    stalled_r = now - a->moved_r > TURN_STALL_STOP_MS / CONTROL_PERIOD_MS;
    /* S2任一侧单独起步困难时，卸掉另一侧。仍按最初停转时刻限时；
     * 两帧之间只等反馈，不把等待间隔误判为助力失败。 */
    if (a->state == AVOID_LEFT && stalled_l != stalled_r &&
        now - (stalled_l ? a->moved_l : a->moved_r) <=
            (TURN_STALL_STOP_MS + 350u) / CONTROL_PERIOD_MS) {
        a->watched = stalled_l ? 1u : 2u;
        if (now - a->encoder_tick <= 100u / CONTROL_PERIOD_MS) {
            if (stalled_l) { *left = -AVOID_PIVOT_ASSIST; a->sign_l = -1; }
            else { *right = AVOID_PIVOT_ASSIST; a->sign_r = 1; }
        }
        return 1;
    }
    if (stalled_l || stalled_r) {
        /* S3 正在等待计数时先停轮；下一帧到达后再判断位移。
         * 保留监视起点，防止间歇到达的零位移帧反复重置堵转计时。 */
        if (a->state == AVOID_OFFSET && a->encoder_tick != now) {
            a->watched = watched;
            return 1;
        }
        if (avoid_can_wait_encoder(a->state) ||
            a->state == AVOID_BACK || a->state == AVOID_ALIGN)
            return fail(a, stalled_l && stalled_r ? "NO MOVE LR" : stalled_l ? "NO MOVE L" : "NO MOVE R");
        return fail(a, "NO MOVE");
    }
    a->progressed = now-a->moved_l > now-a->moved_r ? a->moved_l : a->moved_r;
    /* 把轮子转过的圈数乘轮周即为路程。
     * 先乘后除保留小于一圈的行程；
     * 整型除法会舍去不足一毫米的部分。 */
    mm = pulses * WHEEL_CIRCUMFERENCE_MM_Q / ENCODER_COUNTS_PER_WHEEL_REV;
    /* 转90度时，每侧轮心理论走过直径为轮距的圆周的四分之一。 */
    goal = (AVOID_TRACK_MM * 31416u + 20000u) / 40000u;
    switch (a->state) {
    case AVOID_GAP_APPROACH:
        if (original_line(a, s, mm)) {
            a->ahead = 0;
            enter(a, AVOID_NORMAL, now);
            return 1;
        }
        if (echo > 0 && echo <= (int16_t)AVOID_AHEAD_CM) a->ahead_tick = now;
        if (mm >= (AVOID_GAP_LIMIT_CM - OBSTACLE_STOP_CM) * 10u + 50u) return fail(a, "GAP LIMIT");
        if (now - a->ahead_tick >= 450u / CONTROL_PERIOD_MS) {
            /* 只是前方回波消失（环岛出口/短断线），不应判故障；交回循迹继续找线。 */
            enter(a, AVOID_NORMAL, now);
            return 0;
        }
        speed = 95;
        break;
    case AVOID_LEFT:
        /* 云台在左转期间保持朝车头，测量车身下一步朝向的净空。 */
        if (a->heading_rad >= a->leg_angle) {
            enter(a,AVOID_OFFSET,now); return 1;
        }
        goal=mm+1u+(uint32_t)((a->leg_angle-a->heading_rad)*AVOID_TRACK_MM*0.5f);
        turn = AVOID_PIVOT_SPEED;
        break;
    case AVOID_ALIGN:
        /* 以避障前原线的朝向为零。横穿斜了几度，就少转或多转几度，
         * 否则固定转90度会把横穿时的角度误差原样带回直线。 */
        if (fabsf(a->heading_rad) < 0.035f ||
            (a->heading_rad * previous_heading < 0.0f && fabsf(a->heading_rad) <= 0.12f)) {
            enter(a, AVOID_SEEK, now);
            return 1;
        }
        turn = a->heading_rad < 0 ? AVOID_PIVOT_SPEED : -AVOID_PIVOT_SPEED;
        goal = mm + 1u + (uint32_t)(fabsf(a->heading_rad) * (AVOID_TRACK_MM * 0.5f));
        break;
    case AVOID_PARALLEL:
        /* 沿本次计算的斜边向左前行，直到底盘让开障碍。 */
        goal=mm+30u;
        if (servo_sweep_front_blocked()) return fail(a,"BLOCKED");
        a->sweep_cycle_done = 0;
        /* 即使航向估算偏小，也不能无限延长向左前方的斜边。 */
        if (a->lateral_mm < AVOID_SIDE_MM && !a->side_clear &&
            mm < AVOID_SIDE_MM / fmaxf(0.25f, sinf(a->leg_angle)) + 80u) {
            if (a->sweep_cycle_min_cm == 0) return 1; /* 斜向前进仍须停车复测。 */
            speed=AVOID_SPEED;
            turn=(int16_t)(80.0f*(a->leg_angle + 0.08f*a->lateral_mm/AVOID_SIDE_MM - a->heading_rad));
        } else {
            /* 已完成侧移，仅靠左右轮反向原地回正。侧向回波无效留到
             * S5复测；本拍仍须有编码器反馈，并服从前方近障停车。 */
            a->side_clear=1;
            if (a->heading_rad <= 0.025f) { enter(a,AVOID_BYPASS,now); return 1; }
            turn=-AVOID_PIVOT_SPEED;
        }
        break;
    case AVOID_INWARD:
        if (a->heading_rad <= -(a->leg_angle + AVOID_RETURN_EXTRA_RAD)) { enter(a,AVOID_BACK,now); return 1; }
        goal=mm+30u;
        turn = -AVOID_PIVOT_SPEED;
        break;
    /* 第一次左转完成后，此处的“前进”在原路线坐标里是向左横移，目标是让底盘与障碍侧面错开。 */
    case AVOID_OFFSET:
        goal = AVOID_OFFSET_MM;
        speed = AVOID_SPEED;
        break;
    /* 此时车头又与原线平行。
     * 需要越过的距离包括测得的前方空隙、探头相对底盘的位置、预估的障碍长度和车尾余量。 */
    case AVOID_BYPASS:
    {
        uint32_t base_goal=AVOID_HALF_BODY_MM;
        /* 扫掠期间的安全锁存：正前太近或右侧太近，先停车，避免撞上。 */
        if (servo_sweep_front_blocked()) return fail(a,"BLOCKED");

        /* 走满105毫米时丢弃之前的扫描结果，停车等右扫结束。
         * 右扫中任一角度见近障就继续旁通；下一次净空即可回切。 */
        if (mm < base_goal) {
            a->sweep_cycle_done = 0;
        } else if (!a->await_side_scan) {
            a->await_side_scan = 1;
            a->sweep_cycle_done = 0;
            return 1;
        } else if (a->sweep_cycle_done) {
            a->sweep_cycle_done = 0;
            if (a->sweep_cycle_min_cm > 0 &&
                a->sweep_cycle_min_cm <= (int16_t)AVOID_SIDE_PRESENT_CM) {
                a->await_side_scan = 2;
            } else if (!a->bypass_braked && !(echo > 0 && echo <= OBSTACLE_BRAKE_CM)) {
                enter(a, AVOID_INWARD, now);
                return 1;
            }
        }
        goal = base_goal + AVOID_BYPASS_HARD_EXTRA_MM;
        if ((mm >= base_goal && a->await_side_scan == 1) || mm >= goal) return 1;
        speed = a->sweep_cycle_min_cm == 0 ? AVOID_RETURN_EXTRA_SPEED : AVOID_SPEED;
        break;
    }
    case AVOID_BACK:
        /* 超过预计轮程后继续低速找线。里程可能因打滑漂移，不能用预计横坐标
         * 否决前排连续读到的中央窄线。仅右侧、宽黑和全白均不能交接。 */
        if (a->limit_check) {
            if (echo>0 && echo<=OBSTACLE_BRAKE_CM) return fail(a,"BLOCKED");
            if (s->raw==4u || s->raw==6u || s->raw==12u) {
                if (++a->limit_center_ticks>=3u) {
                    a->completed++;
                    enter(a,AVOID_NORMAL,now);
                    a->handoff_tick=now; a->handoff_guard=1;
                    return 0;
                }
                /* Keep rolling while confirming the central stripe. */
                if (mm < AVOID_BACK_LIMIT_MM && now-a->entered <= 14000u/CONTROL_PERIOD_MS) {
                    speed=65;
                    break;
                }
            } else a->limit_center_ticks=0;
            /* 仅全白或右侧先扫到线时沿原方向继续靠近；中央/左侧随时接管。 */
            if (!a->stripe_state && (s->raw == 0 || s->raw == 8 || s->raw == 16 || s->raw == 24) &&
                mm < AVOID_BACK_LIMIT_MM &&
                now-a->entered <= 14000u/CONTROL_PERIOD_MS) {
                a->limit_tick=now;
                speed=AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT;
                break;
            }
            /* 左侧已压线时原地小幅找中央，避免停着等线自行移动。 */
            if (s->raw==1u || s->raw==2u || s->raw==3u) {
                *left=-AVOID_PIVOT_SPEED; *right=AVOID_PIVOT_SPEED;
                a->sign_l=-1; a->sign_r=1;
            }
            if (a->stripe_state && (s->raw==8u || s->raw==16u || s->raw==24u)) {
                *left=AVOID_PIVOT_SPEED; *right=-AVOID_PIVOT_SPEED;
                a->sign_l=1; a->sign_r=-1;
            }
            /* 最后两拍才见中央时，留足三拍确认；最多多等20ms。 */
            if (a->limit_center_ticks && now-a->limit_tick <
                (AVOID_APPROACH_GRACE_MS + (a->stripe_state ? 670u : 320u))/CONTROL_PERIOD_MS) return 1;
            if (now-a->limit_tick >= (AVOID_APPROACH_GRACE_MS + (((a->stripe_state || (s->raw & 3u)) && s->raw) ? 650u : 300u))/CONTROL_PERIOD_MS) {
                *left=*right=0;
                /* 前排全白：停稳复核后仍没有任何线，说明回切行程或航向偏差较大，
                 * 交给 S9 原地扫线再找一次，而不是直接锁存停车。
                 * 看到的是右侧/非原线的黑线则仍然停车，避免跟着旁线走。 */
                if (!(s->raw & 31u) || a->stripe_state || (s->raw & 3u)) { enter(a, AVOID_SEEK, now); return 1; }
                return fail(a,"NO LINE");
            }
            return 1;
        }
        /* 弯道的切线方向与避障前的直线不同。先看前排是否沿窄线
         * 连续走过一段距离；满足条件后按当前黑线交接，无需回到旧航向。
         * 中排也压在内侧时缩短确认距离，断线路段则加长，排除短黑块。 */
        {
            uint8_t central=s->raw==4u || s->raw==6u || s->raw==12u;
            /* 中央窄线直接启动前排跟随，无需中排或预计位置确认。 */
            if (central) {
                uint32_t needed=a->confirm_from_gap ? SENSOR_ROW_GAP_MM/2u : (AVOID_VERIFY_MM+1u)/2u;
                uint32_t travel;
                /* 进入仅前排模式后重新计算沿线行程，排除横穿时的旧脉冲。 */
                if (!a->verifying) {
                    a->verifying=1;
                    a->forward_counts=0;
                }
                travel=a->forward_counts*WHEEL_CIRCUMFERENCE_MM_Q/ENCODER_COUNTS_PER_WHEEL_REV;
                if (travel >= needed && !(echo>0 && echo<=OBSTACLE_BRAKE_CM)) {
                    a->completed++;
                    enter(a,AVOID_NORMAL,now);
                    a->handoff_tick=now; a->handoff_guard=1;
                    return 0;
                }
                if ((fabsf(a->heading_rad)<0.95f || fabsf(a->lateral_mm)<=AVOID_LANE_MM) && (!a->stripe_state || fabsf(a->heading_rad)>=AVOID_REJOIN_HANDOFF_RAD || a->confirm_from_gap)) {
                    /* 此时左右轮差只取前排误差。 */
                    a->stripe_state=1;
                    a->line_seen_tick=now; a->seen_error=s->error;
                    speed=107; turn=(int16_t)(STEER_SIGN*s->error/2);
                    break;
                }
            } else if (s->raw || !a->stripe_state ||
                       fabsf(a->heading_rad) > AVOID_REJOIN_HANDOFF_RAD ||
                       now-a->line_seen_tick > 60u/CONTROL_PERIOD_MS) {
                /* 已对正时容许短暂探头间隙。空白拍不累计，偏线和横穿重新验证。 */
                a->verifying=0;
            }
        }
        {
        /* 里程推算的横向位置在打滑后会漂移，不能反过来否决一条真实的光电
         * 证据。回切行程已走过大半、车已经回到原线附近（|lateral|≤半条侧移）
         * 时，只要看到一簇窄线就先进入 stripe 跟随；是否真的回到原线仍由
         * 后面的中央连续确认和 original_line 决定，不会凭这一下直接交接。 */
        float front_y = a->lateral_mm + SENSOR_ROW_GAP_MM * sinf(a->heading_rad);
        uint8_t hint_bits = s->raw & 31u;
        uint8_t hint_groups = (uint8_t)(hint_bits & (uint8_t)~(hint_bits << 1));
        uint8_t hint = (uint8_t)((hint_bits & (AVOID_REJOIN_MASK | 4u)) && hint_groups && !(hint_groups & (hint_groups - 1u)) &&
            !(hint_bits & (hint_bits << 1) & (hint_bits << 2)) &&
            s->error >= -100 && s->error <= 100 &&
            fabsf(front_y) <= 2.0f * AVOID_LANE_MM &&
            fabsf(a->lateral_mm) <= AVOID_SIDE_MM / 2.0f);
        if (a->stripe_state || hint || ((s->raw & AVOID_REJOIN_MASK) &&
            fabsf(front_y) <= AVOID_LANE_MM)) {
            float angle=a->heading_rad;
            if (!a->stripe_state) {
                a->stripe_state=1;
                a->line_seen_tick=now;
            }
            if (s->raw & 31u) {
                a->line_seen_tick=now;
                a->seen_error=s->error;
            }
            /* 左侧探头已锁存接线。黑线移到中央表示正在对正，应继续跟随。 */
            if ((s->raw == 2u || s->raw == 4u || s->raw == 6u || s->raw == 8u || s->raw == 12u) && fabsf(angle) < AVOID_REJOIN_HANDOFF_RAD) {
                if (a->confirm_from_gap) { enter(a,AVOID_SEEK,now); return 1; }
                a->completed++;
                enter(a,AVOID_NORMAL,now);
                a->handoff_tick=now;
                a->handoff_guard=1;
                return 0;
            }
            if (now-a->line_seen_tick > 450u/CONTROL_PERIOD_MS && fabsf(angle)<0.30f) {
                enter(a,AVOID_SEEK,now);
                return 1;
            }
            if (now-a->line_seen_tick > 700u/CONTROL_PERIOD_MS) { enter(a,AVOID_ALIGN,now); return 1; }
            /* Rotate around the forward probe while the axle moves toward
             * the stripe. cos/sin avoid a singularity near a 90 degree entry. */
            speed=(int16_t)(110.0f*cosf(angle));
            turn=(int16_t)(-110.0f*(AVOID_TRACK_MM*0.5f/SENSOR_ROW_GAP_MM)*sinf(angle)
                           + STEER_SIGN*a->seen_error/3);
            if (speed<20) speed=20;
            break;
        }
        }
        /* 横向距离换算为沿斜边的轮程，浅角回切需要更长距离。 */
        if (mm >= fminf(AVOID_SIDE_MM + 230u,
                        AVOID_SIDE_MM / fmaxf(0.25f, sinf(a->leg_angle + AVOID_RETURN_EXTRA_RAD)) + 100u)) {
            a->limit_check=1; a->limit_tick=now;
            if (mm < AVOID_BACK_LIMIT_MM && !(s->raw & 7u) && now-a->entered <= 14000u/CONTROL_PERIOD_MS) {
                speed=AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT;
                break;
            }
            return 1;
        }
        speed=AVOID_SPEED + AVOID_BACK_SPEED_INCREMENT;
        if (mm >= AVOID_SIDE_MM / 2u && a->lateral_mm <= 0) {
            if (!a->return_extra_active) {
                a->return_extra_active=1; a->return_extra_started=now;
            }
            if (a->confirm_from_gap && !(s->raw & 31u) && now-a->return_extra_started >= AVOID_RETURN_EXTRA_MS / CONTROL_PERIOD_MS) {
                enter(a,AVOID_ALIGN,now);
                return 1;
            }
            speed=AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT;
        }
        break;
    case AVOID_SEEK:
        {
            uint8_t bits=s->raw & 31u;
            uint8_t groups=bits & (uint8_t)~(bits << 1);
            uint8_t nearby=fabsf(a->lateral_mm)<=AVOID_LANE_MM;
            uint8_t front=nearby && groups && !(groups & (groups-1u)) &&
                          !(bits & (bits << 1) & (bits << 2));
            uint8_t aligned=front && s->error >= -50 && s->error <= 50;
            uint8_t remembered = a->rejoin != REJOIN_FIND;
            uint32_t unseen;
            if (front) {
                a->line_seen_tick=now;
                a->saw_candidate=1;
            }
            unseen=now-a->line_seen_tick;
            /* 决策表按优先级执行：中央单线验证、偏线对准、短暂漏检、
             * 最后才是按原航向寻找。宽黑和分簇不能建立新的线记忆。 */
            /* 仅已在原车道内连续验证中央窄线时，允许走完最后一段确认距离。
             * 空白、多线或超出车道立即恢复350mm限程。 */
            if (mm>=350u && !(mm<350u+AVOID_VERIFY_MM && aligned && in_return_lane(a) &&
                a->rejoin==REJOIN_VERIFY && a->verifying)) return fail(a,a->rejoin==REJOIN_FIND ? "NO LINE" :
                                        a->rejoin==REJOIN_ALIGN ? "ALIGN LOST" : "VERIFY LOST");
            if (front) {
                a->seen_error=s->error;
                a->seen_heading=a->heading_rad;
                a->rejoin=aligned && in_return_lane(a) ? REJOIN_VERIFY : REJOIN_ALIGN;
                a->acquire_missing=0;
            } else if (!nearby || bits) a->rejoin=REJOIN_FIND;
            else if (remembered) a->rejoin=REJOIN_ALIGN;
            if (a->rejoin!=REJOIN_VERIFY) a->verifying=0;
            if (original_line(a,s,a->forward_counts * WHEEL_CIRCUMFERENCE_MM_Q /
                              ENCODER_COUNTS_PER_WHEEL_REV) && a->rejoin==REJOIN_VERIFY) {
                    a->completed++;
                    enter(a,AVOID_NORMAL,now);
                    a->handoff_tick=now; a->handoff_guard=1;
                    /* 已沿原线确认过一段行程，带着向前轮速交接给循迹，
                     * 避免先停车再从零爬升，窄线处容易卡住。 */
                    *left = *right = ARC_INNER_MIN;
                    return 1;
            }
            /* 见线后主动按实际黑线纠偏，不再按入段编码器航向直走。 */
            if (front) {
                turn=STEER_SIGN * s->error * 3 / 4;
                speed=65;
                if (s->error<=-100 || s->error>=100) {
                    speed=0;
                    turn=s->error<0 ? AVOID_PIVOT_SPEED : -AVOID_PIVOT_SPEED;
                }
            } else if (a->rejoin==REJOIN_ALIGN && remembered) {
                /* 已接触黑线又丢失时禁止斜着继续直冲。 */
                /* 短暂扫过窄线时先反向找回，超过150ms就按里程航向
                 * 低速接近。全段仍受350mm和超时保护。 */
                float remaining = a->seen_heading - a->heading_rad -
                                  a->seen_error * 0.15f / SENSOR_ROW_GAP_MM;
                if (++a->acquire_missing < 15u && fabsf(remaining)>0.02f)
                    turn=remaining>0 ? 90 : -90;
                else a->rejoin=REJOIN_FIND;
            } else {
                speed=65;
                turn=(int16_t)(-a->lateral_mm-120.0f*a->heading_rad);
                if (turn>35) turn=35;
                if (turn< -35) turn=-35;
            }
            /* 边滚动边回正时用里程航向抑制摆动。原地对线仍由实际探头决定。 */
            /* 一旦失去可信线位，限制主动前进时间，改为左右原地扫线。
             * 已确认的断线路段在首次见线前保留有限接近行程。 */
            if (!front && !a->saw_candidate && a->confirm_from_gap && mm<165u)
                a->line_seen_tick=now;
            else if (!front && unseen>=450u/CONTROL_PERIOD_MS) {
                if (unseen>=1500u/CONTROL_PERIOD_MS) return fail(a,"NO LINE");
                speed=0;
                turn=(unseen<800u/CONTROL_PERIOD_MS ? AVOID_SEEK_SCAN_TURN : -AVOID_SEEK_SCAN_TURN);
                if (a->seen_error>0) turn=-turn;
            }
            if (speed && nearby && front)
                turn -= (int16_t)(60.0f * a->heading_rad);
            if (speed && turn>90) turn=90;
            if (speed && turn< -90) turn=-90;
        }
        break;
    default:
        return fail(a, "STATE");
    }
    if (a->state == AVOID_BYPASS && a->bypass_braked) {
        if ((echo > 0 && echo <= OBSTACLE_BRAKE_CM) ||
            now - a->bypass_brake_tick > 250u / CONTROL_PERIOD_MS)
            return fail(a,"BLOCKED");
        if (echo < 0) return 1;
        a->bypass_braked = 0;
    }
    if (speed && echo > 0 && echo <= OBSTACLE_BRAKE_CM) {
        if (a->state == AVOID_BYPASS) {
            a->bypass_braked = 1;
            a->bypass_brake_tick = now;
            return 1;
        }
        return fail(a, "BLOCKED");
    }
    if (a->state != AVOID_BACK && a->state != AVOID_SEEK && a->state != AVOID_GAP_APPROACH && mm >= goal) {
        if (a->state == AVOID_OFFSET) {
            /* 前方近障已在上面检查。斜向直行交接时保留本拍的前进指令。 */
            *left = *right = speed;
        }
        enter(a, (avoid_state_t)(a->state + 1), now);
        return 1;
    }
    if (!speed && a->state != AVOID_SEEK) {
        /* 末段仍按行程减速；中途停住也可助力。恢复行程后立即撤销助力。 */
        if (a->state != AVOID_PARALLEL && a->state != AVOID_INWARD && a->state != AVOID_ALIGN &&
            now - a->progressed >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS &&
            now - a->encoder_tick <= 100u / CONTROL_PERIOD_MS)
            turn = turn > 0 ? AVOID_PIVOT_ASSIST : -AVOID_PIVOT_ASSIST;
        else if (mm + 25u >= goal) turn = (turn > 0 ? 1 : -1) * (AVOID_PIVOT_SPEED * 4 / 5);
    }
    /* 直行时左轮行程偏大就略减左轮、加右轮，限制无线段的航向漂移。 */
    if (speed && !(a->state==AVOID_BACK && a->stripe_state) && a->state != AVOID_SEEK && a->state != AVOID_PARALLEL) {
        turn = (int16_t)(((int32_t)dl - (int32_t)dr) / 12);
        if (turn > 18) turn = 18;
        if (turn < -18) turn = -18;
    }
    /* Add up to nineteen degrees while rolling, after clearing the corner.
     * Central/left line evidence and close sonar returns take priority. */
    if (a->state == AVOID_BACK && speed && !a->stripe_state && !a->confirm_from_gap &&
        !a->limit_check && !a->return_near && !(s->raw & 7u) &&
        mm >= AVOID_BACK_TRIM_MM && a->heading_rad < -0.5f) {
        float remaining = a->heading_rad + a->leg_angle + AVOID_RETURN_EXTRA_RAD + AVOID_BACK_TRIM_RAD;
        if (remaining > 0.0f) {
            turn = -(int16_t)(remaining * 220.0f + 3.0f);
            if (turn < -55) turn = -55;
        } else turn = 0;
    }
    /* 把本段计划的前进和转向分给两个车侧。
     * 指针前的 * 表示把结果写回主程序提供的变量。 */
    /* 转角由左右编码器差决定；前向净空变小时同比减小轮令，
     * 保留曲率。两次超声回波之间保留读数，避免逐拍忽快忽慢。 */
    if (a->return_near && (now-a->return_echo_tick)*CONTROL_PERIOD_MS <= 200u) {
        speed = speed*4/5; turn = turn*4/5;
    }
    /* 同一段连续运动内限制单轮的变化量。障碍、超时等停轮分支
     * 已在上方返回，换向停稳和堵转助力不经过这里的限幅。 */
    *left = speed - turn;
    *right = speed + turn;
    if ((last_l || last_r) && !a->return_near &&
        a->state == AVOID_BACK && a->stripe_state && !a->limit_check && !a->confirm_from_gap) {
        /* 两侧按同一比例接近目标，避免两轮同时被截成相同速度而错过黑线。 */
        const int16_t step = 16;
        int16_t dl_cmd = *left - last_l, dr_cmd = *right - last_r;
        int16_t peak = dl_cmd < 0 ? -dl_cmd : dl_cmd;
        if (dr_cmd > peak) peak = dr_cmd;
        if (-dr_cmd > peak) peak = -dr_cmd;
        if (peak > step) {
            *left = last_l + dl_cmd * step / peak;
            *right = last_r + dr_cmd * step / peak;
        }
    }
    a->last_l = *left;
    a->last_r = *right;
    /* 回切的右转和随后横穿需要克服静摩擦。只在有新鲜反馈且该侧
     * 持续不动时给它一次持续到恢复的有限助力，另一侧按原目标走。 */
    if ((avoid_can_wait_encoder(a->state) ||
         a->state == AVOID_BACK || a->state == AVOID_ALIGN) &&
        now-a->encoder_tick <= 100u / CONTROL_PERIOD_MS) {
        int16_t assist = a->state == AVOID_LEFT ? AVOID_PIVOT_ASSIST : AVOID_RETURN_ASSIST;
        if ((watched & 1u) && now-a->moved_l >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS)
            *left = *left < 0 ? -assist : assist;
        if ((watched & 2u) && now-a->moved_r >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS)
            *right = *right < 0 ? -assist : assist;
    }
    a->watched = ((*left >= 40 || *left <= -40) ? 1u : 0u) |
                 ((*right >= 40 || *right <= -40) ? 2u : 0u);
    a->sign_l = *left >= 0 ? 1 : -1;
    a->sign_r = *right >= 0 ? 1 : -1;
    return 1;
}

