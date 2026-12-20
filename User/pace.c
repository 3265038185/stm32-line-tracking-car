/* 用编码器测得的车轮行程把各路段的目标速度换成 AT8236 的归一化轮令。
 * 这里不额外套用积分环。驱动板内已有速度闭环，控制器只在匀速直线
 * 估算映射关系，车轮停转或回包中断时不能靠不断增加油门去追时间。 */
#include "pace.h"
#include "car_config.h"

#define ONE_Q8 256u  /* 乘以 256 再除以 256，原轮令不变。 */

static uint32_t wheel_delta(uint32_t current, uint32_t previous)
{
    uint32_t delta = current - previous;  /* 计数器越过 32 位边界时仍得到模差。 */
    return delta > 0x7fffffffu ? 0u - delta : delta;  /* 安装方向只影响符号，标定只用路程。 */
}

static uint16_t magnitude(int16_t v)
{
    return (uint16_t)(v < 0 ? -v : v);  /* 对正转、反转使用相同的绝对值限制。 */
}

static void learn_speed(pace_t *p, uint32_t now, uint32_t fl, uint32_t fr)
{
    uint32_t dt = (now - p->learn_tick) * CONTROL_PERIOD_MS;  /* 用实际经过时间，避免把串口延迟算作减速。 */
    uint32_t mean = (uint32_t)(p->left + p->right) / 2u;  /* 此处仅在两轮均向前且指令接近时调用。 */
    int8_t sign_l = (fl - p->learn_l) > 0x7fffffffu ? -1 : 1;
    int8_t sign_r = (fr - p->learn_r) > 0x7fffffffu ? -1 : 1;
    uint32_t dl, dr, gain;  /* 左右前轮净脉冲数和本窗口估算的换算系数。 */

    if (!p->learning || mean + 8u < p->learn_cmd || mean > p->learn_cmd + 8u) {
        p->learning = 1u;  /* 上电、加速或刚回到直道，先等电机响应稳定。 */
        p->learn_cmd = (uint16_t)mean;  /* 保存这段近似恒定的轮令，不能拿提速前的距离配提速后的指令。 */
        p->learn_tick = now;  /* 重新计稳定时间。 */
        return;
    }
    if (p->learning == 1u) {
        if (dt < 150u) return;  /* 滤掉刚进入匀速档时的速度滞后。 */
        p->learn_l = fl;  /* 从新回包取出起点，之前的滑行不参与计算。 */
        p->learn_r = fr;  /* 同时记录另一侧，便于排除单轮受阻。 */
        p->learn_tick = now;
        p->learning = 2u;  /* 从这一帧开始累计轮程。 */
        return;
    }
    if (dt < 200u) return;  /* 跨多次回包取平均，减小单帧波动。 */
    dl = wheel_delta(fl, p->learn_l);  /* 窗口内左轮走过的脉冲。 */
    dr = wheel_delta(fr, p->learn_r);  /* 窗口内右轮走过的脉冲。 */
    p->learn_l = fl; p->learn_r = fr; p->learn_tick = now;  /* 无论样本是否采用，都从新帧开始下一段。 */
    if (dt > 400u || dl < 30u || dr < 30u || dl > 10000u || dr > 10000u ||
        dl * 4u > dr * 5u || dr * 4u > dl * 5u) return;  /* 过短、跳变、两轮明显不同步都不能据此提速。 */

    /* v = 两轮平均脉冲 × 轮周 ÷ 每圈脉冲 ÷ 秒数。
     * 再除以实际轮令，结果放大1000保存。仅在标定时执行64位除法。 */
    gain = (uint32_t)((uint64_t)(dl + dr) * WHEEL_CIRCUMFERENCE_MM_Q * 1000000u /
        (2ull * ENCODER_COUNTS_PER_WHEEL_REV * dt * p->learn_cmd));
    if (gain < PACE_GAIN_MIN || gain > PACE_GAIN_MAX) return;  /* 超出可信范围，拒绝用异常低速放大轮令。 */
    p->forward_l = sign_l; p->forward_r = sign_r;  /* 只有双轮速度合理的直行才可辨识各侧的计数方向。 */
    if (!p->gain_milli || gain > p->gain_milli)
        p->gain_milli = (uint16_t)gain;  /* 车比预计快时，立即修正，防止再加速。 */
    else if (gain * 4u >= p->gain_milli * 3u && mean < DRIVER_COMMAND_LIMIT * 4u / 5u)
        p->gain_milli = (uint16_t)((7u * p->gain_milli + gain + 4u) / 8u);  /* 只慢慢补偿电量变化，不追逐饱和或打滑。 */
}

void pace_sample(pace_t *p, uint32_t now, uint32_t frame, uint32_t fl, uint32_t fr)
{
    uint32_t dt = (now - p->sample_tick) * CONTROL_PERIOD_MS;  /* 同一帧被多次读取不能视为多次测速。 */
    uint32_t dl, dr;
    if (!PACE_ENABLE) return;  /* 关闭功能时不标定，G保持为零。 */
    if (dt > PACE_STALE_MS) {
        if (p->valid_motion && (p->left || p->right) && p->stale_events < 65535u)
            p->stale_events++;  /* 下降沿计一次，避免把断帧的每一拍都算作新故障。 */
        p->valid_motion = 0u;  /* 编码器长时间没有更新，撤销提速许可。 */
        p->learning = 0u;  /* 恢复后重新建立窗口，不能把缺帧时间当成慢车。 */
    }
    p->fade_ticks = 0u;  /* 正常回包不影响驾驶。 */
    if (frame == p->frame) {
        /* 只在已有可信读数且临近超时时预收油。到超时点已经是原倍率，
         * 新帧若直接报告停转、跳变等异常，则仍立即撤销全部提速。 */
        if (p->valid_motion && dt <= PACE_STALE_MS && dt + PACE_FEEDBACK_FADE_MS > PACE_STALE_MS)
            p->fade_ticks = (uint8_t)((PACE_STALE_MS - dt) / CONTROL_PERIOD_MS + 1u);
        return;
    }
    dl = wheel_delta(fl, p->prev_l); dr = wheel_delta(fr, p->prev_r);  /* 用相邻有效帧的轮程检查异常。 */
    p->frame = frame; p->sample_tick = now;  /* 记录新帧序号和到达节拍。 */
    p->valid_motion = dt && dt <= PACE_STALE_MS &&
        dl <= 18u * dt + 30u && dr <= 18u * dt + 30u &&
        (dl >= 3u || dr >= 3u);  /* 静止、计数复位和跳帧不算有效运动。 */
    if (p->steady && (dl < 3u || dr < 3u)) p->valid_motion = 0u;  /* 匀速直道上单侧无进展时也撤掉提速。 */
    /* 方向只需连续两帧一致的双轮正走数据。完整速度标定需要更长的匀速段。
     * 这里不设置 gain_milli，不能靠符号确认解锁提速。 */
    if (!p->gain_milli && p->steady && p->valid_motion && dl*4u<=dr*5u && dr*4u<=dl*5u) {
        int8_t sl = fl-p->prev_l > 0x7fffffffu ? -1 : 1;
        int8_t sr = fr-p->prev_r > 0x7fffffffu ? -1 : 1;
        if (sl == p->vote_l && sr == p->vote_r) {
            p->forward_l = sl;
            p->forward_r = sr;
        }
        p->vote_l = sl;
        p->vote_r = sr;
    } else p->vote_l = p->vote_r = 0;
    p->prev_l = fl; p->prev_r = fr;  /* 无论样本是否通过检查，下一次都和当前帧比较。 */
    if (!p->valid_motion || !p->steady) p->learning = 0u;
    else learn_speed(p, now, fl, fr);  /* 只有直行时才估计轮速系数。 */
}

/* 对应路段希望达到的“实际轮速 / 原轮令”比例，单位同 gain_milli。
 * 先用确定的路段基准换算，避免弯道因两轮平均值变小而自动补快。 */
static uint32_t pace_ratio(pace_mode_t mode)
{
    switch (mode) {
    case PACE_STRAIGHT:
    case PACE_CONNECTOR: return PACE_CRUISE_MM_S * 1000u / TRACK_REFERENCE_SPEED;
    case PACE_RING: return PACE_RING_MM_S * 1000u / BASE_SPEED_ALIGN;
    /* 按圆弧基准换算切点速度，减轻接近分叉时先慢后快的落差。 */
    case PACE_RING_LEAD: return PACE_FORK_MM_S * 1000u / BASE_SPEED_ALIGN;
    case PACE_SMALL_LOOP: return PACE_SMALL_MM_S * 1000u / SMALL_LOOP_SPEED;
    case PACE_BEND: return PACE_BEND_MM_S * 1000u / TRACK_REFERENCE_SPEED;
    case PACE_GUARD: return PACE_GUARD_FACTOR;
    case PACE_GAP_APPROACH:
    case PACE_AVOID: return PACE_AVOID_FACTOR;
    default: return 0u;  /* 未识别的工况不提速。 */
    }
}

/* 让普通弯保持滚动。正差速表示右轮快、向左转。
 * 轮距150 mm 时，半径150 mm的弯需要 (右-左)/(右+左) 约为0.5。
 * 先控制车身速度和转向量，再拆成两轮，避免内轮过零造成长时间停顿。 */
void pace_bend(pace_t *p, uint8_t mask, uint8_t ring, int16_t old_l, int16_t old_r, int16_t *left, int16_t *right)
{
    int16_t mean = (old_l + old_r) / 2;  /* 上一拍车身速度。 */
    int16_t diff = (old_r - old_l) / 2;  /* 上一拍转向量。 */
    int16_t speed = (*left + *right) / 2;  /* 不主动推高普通巡航速度。 */
    int16_t wanted, limit;
    int8_t sign = (mask & 3u) ? 1 : -1;
    /* 短时压到左二或右二，保留前进量，通过差速找回中央。
     * 连续偏移超过80毫秒，或外侧探头亮起，仍由原弯道算法接手。 */
    if (!ring && mask == 4u && p->trim_ticks && p->trim_ticks <= 80u / CONTROL_PERIOD_MS &&
        mean >= 180 && diff >= -35 && diff <= 35) {
        /* 小偏移回中后，收掉残余差速。保持车身前进量，避免马上反向纠偏。 */
        diff = diff > 10 ? diff - 10 : diff < -10 ? diff + 10 : 0;
        *left = mean - diff;
        *right = mean + diff;
        if (!diff) p->trim_ticks = 0;
        return;
    }
    if (!ring && mean > 0 && (mask == 2u || mask == 6u || mask == 8u || mask == 12u)) {
        if (p->trim_ticks < 255u) p->trim_ticks++;
        if (p->trim_ticks <= 80u / CONTROL_PERIOD_MS && mean >= 180 && diff >= -60 && diff <= 60) {
            wanted = sign * ((mask & 4u) ? 18 : 35);
            if (diff < wanted - 10) diff += 10;
            else if (diff > wanted + 10) diff -= 10;
            else diff = wanted;
            *left = mean - diff;
            *right = mean + diff;
            p->edge_ticks = 0;
            return;
        }
    } else p->trim_ticks = 0;
    if (mask != p->edge_mask) p->edge_ticks = 0u;  /* 换侧或回中就重计。 */
    p->edge_mask = mask;
    if (mask == 1u || mask == 16u) {
        if (p->edge_ticks < 255u) p->edge_ticks++;
        if (p->edge_ticks >= 250u / CONTROL_PERIOD_MS) return;  /* 长期只见边缘时保留原急转能力。 */
    }
    if (mean <= 0 || (!ring && mask == 4u && !diff && *left == *right)) return;
    if (ring) {
        /* 圆环上即使中央压线，下一段仍是圆弧，需保留由轮距和半径算出的差速。
         * 当前排从左二回到中央、再扫向右二时，逐步减小左转并允许小幅反向修正。
         * R 取配置中的黑线半径。假设中排靠近车身转动中心，前排在其前方 L，中心轨迹半径
         * 约为 sqrt(R²-L²)。用 R-L²/(2R) 的近似，320 mm 对应约298 mm。
         * 预先带上这点差速，减少中央、空隙和内侧探头反复切换。 */
        uint32_t radius = LOWER_RING_RADIUS_MM;
        if (SENSOR_ROW_GAP_MM < radius)
            radius -= SENSOR_ROW_GAP_MM * SENSOR_ROW_GAP_MM / (2u * radius);
        speed = BASE_SPEED_ALIGN;
        wanted = (int16_t)((speed * AVOID_TRACK_MM + radius) / (2u * radius));
        if (mask != 4u) wanted += sign * ((mask & 17u) ? 78 : (mask & 4u) ? 19 : 38);
    } else if (mask == 4u) {
        wanted = 0;  /* 已居中，迅速消除旧差速。 */
    } else {
        if (mask & 17u) {
            limit = 165;
            wanted = (mask == 1u || mask == 16u) ? 112 : 90;
        } else if (mask & 4u) {
            limit = 265;
            wanted = 32;  /* 仅偏半格。 */
        } else {
            limit = 215;
            wanted = 58;  /* 相邻内侧单路见黑。 */
        }
        /* 从轻微偏移进入持续纠偏时，先保住前进量。只有外沿压线才需要快速减速。 */
        if (mean > limit) {
            int16_t fall = (mask & 17u) ? 19 : 8;
            mean = mean - limit > fall ? mean - fall : limit;
        }
        else if (speed > mean) mean = speed > mean + 7 ? mean + 7 : speed;
        if ((mask & 17u) && mean > limit && mean < limit + 7) mean = limit;
        if (wanted > mean - 36) wanted = mean > 36 ? mean - 36 : 0;
        wanted *= sign;
        speed = mean;
    }
    /* 同一条圆弧上，中央与左二来回交替时不能一拍就改变大半个转向量。
     * 普通路段的内侧探头同样分拍调整，外沿和紧急换向仍能快速纠偏。 */
    {
        int16_t step = 24;  /* 偏到最外侧，优先尽快纠偏。 */
        if (!(mask & 17u) && (ring || diff * wanted >= 0))
            step = 14;  /* 稳定跟弧或同侧细调。过小会让真实弧线频繁扫出探头。 */
        if (wanted > diff + step) diff += step;
        else if (wanted < diff - step) diff -= step;
        else diff = wanted;
    }
    *left = speed - diff; *right = speed + diff;  /* 恢复轮令，外侧增加的量等于内侧减少的量。 */
}

void pace_drive(pace_t *p, uint32_t now, pace_mode_t mode, int16_t left, int16_t right)
{
    uint32_t peak = magnitude(left) > magnitude(right) ? magnitude(left) : magnitude(right);
    uint32_t scale = ONE_Q8;  /* 默认保留原有速度。 */
    uint32_t old = p->scale_q8 ? p->scale_q8 : ONE_Q8;  /* 上电时倍率从一开始。 */
    uint32_t limit = DRIVER_COMMAND_LIMIT;  /* 驱动板发出指令前还有独立硬限制。 */

    uint8_t gap = mode == PACE_GAP || mode == PACE_RING_GAP || mode == PACE_LINE_GAP;
    uint32_t road = p->road_limit ? p->road_limit : PACE_CRUISE_MM_S;
    p->road_limit = 0;  /* 一次性使用，不能把入口限速带到独立避障动作。 */
    if (peak && !p->started) {
        p->start_tick = now;  /* 从第一条非零轮令开始计时，不包括上电自检。 */
        p->started = 1u;
    }
    if (!gap) p->gap_ticks = 0u;
    else if (p->gap_ticks < 255u) p->gap_ticks++;  /* 几拍短间隙保持速度，更长空白交回原找线逻辑。 */
    if (PACE_ENABLE && !p->gain_milli && p->valid_motion &&
        (mode == PACE_STRAIGHT || mode == PACE_CONNECTOR) && peak > PACE_LEARN_COMMAND) {
        /* 一看到可靠反馈就以较低轮令标定，避免高速底盘在第一段短直线上冲出去。 */
        scale = PACE_LEARN_COMMAND * ONE_Q8 / peak;
    }
    if (PACE_ENABLE && !p->gain_milli && p->valid_motion && mode == PACE_BEND &&
        left > 0 && right > 0 && left + right > 2 * PACE_LEARN_COMMAND) {
        /* 未完成标定时，中线和内侧探头切换也沿用直行标定的平均速度上限。 */
        scale = 2u * PACE_LEARN_COMMAND * ONE_Q8 / (uint32_t)(left + right);
    }
    if (PACE_ENABLE && peak && p->gain_milli && p->valid_motion && mode != PACE_STANDARD) {
        uint32_t requested = pace_ratio(mode) * ONE_Q8 / p->gain_milli;  /* 按实测换算轮速倍率。 */
        /* 避障轮令只有巡航的大约一半。按较小基准换算同样的实体加速度，
         * 避免每次原地转向都花太长时间爬过电机的低速死区。 */
        uint32_t step = mode == PACE_AVOID ? PACE_RISE_Q8 * 2u : PACE_RISE_Q8;
        uint32_t max_cmd = PACE_MAX_WHEEL_MM_S * 1000u / p->gain_milli;  /* 另限估计的轮缘速度。 */
        if (mode == PACE_PASS) {
            requested = old;  /* 下十字直穿时不提速，也不重新学习轮速。 */
            /* 直穿刚结束时，路段上限从205变成155。只在保护窗口内、两侧
             * 均直行且有反馈时按上一拍实发速度分步收油，防止同时急刹。
             * 新分叉、避障或丢线一旦接管，就不再使用这一小段过渡。 */
            if (road == PACE_FORK_MM_S && left == right && p->left > 0 && p->left == p->right) {
                uint32_t speed = (uint32_t)p->left * p->gain_milli / 1000u;
                if (speed > road + PACE_RISE_MM_S && speed <= PACE_ROAD_MM_S)
                    road = speed - PACE_RISE_MM_S;
            }
        }
        if (requested > PACE_MAX_Q8) requested = PACE_MAX_Q8;  /* 不能因小分母而无限增速。 */
        if (requested < ONE_Q8) requested = ONE_Q8;  /* 车速已达到目标时，保留原来的控制精度。 */
        if (gap) {
            /* 三种空白共用同一计数，转入寻线时不能重获一轮宽限时间。
             * 只短时保留当前倍率，前排持续丢线仍由主程序减速、寻找和停车。 */
            uint32_t hold_ms = mode == PACE_RING_GAP ? PACE_RING_GAP_MS :
                               mode == PACE_LINE_GAP ? PACE_GAP_BRIDGE_MS : 40u;
            /* 上一拍正在收速时，全白不能让倍率跳回1。短空白保持，持续空白撤销增益。 */
            requested = p->gap_ticks * CONTROL_PERIOD_MS <= hold_ms || old < ONE_Q8 ? old : ONE_Q8;
        }
        if (mode == PACE_APPROACH) {
            /* 在触发左转前降低实际前进速度。只收油，不把低速转弯重新提快。 */
            uint32_t average = (uint32_t)(left + right) / 2u;
            requested = average ? PACE_APPROACH_MM_S * 1000u * ONE_Q8 /
                                  (average * p->gain_milli) : ONE_Q8;
            if (requested > old) requested = old;
        }
        if ((mode == PACE_AVOID || mode == PACE_GAP_APPROACH) && requested > PACE_AVOID_MAX_Q8)
            requested = PACE_AVOID_MAX_Q8;
        scale = requested;  /* 左右侧必须采用完全相同的倍率。 */
        /* 断线接近时基础轮令从285切到95。此时按下面的实际前进量限加速，
         * 若再沿用上一拍直道倍率，等效速度会先降到约三分之一再回升。 */
        if (mode != PACE_GAP_APPROACH && scale > old + step) scale = old + step;
        if (old > scale + PACE_FALL_Q8 && mode != PACE_AVOID && mode != PACE_GAP_APPROACH)
            scale = old - PACE_FALL_Q8;  /* 危险停车由零轮令直接旁路，不延迟制动。 */
        if (max_cmd < limit) limit = max_cmd;
        if (limit < peak) limit = peak;  /* 不削弱原有转弯所需的单轮指令。 */
        /* 入弯前先为外轮留出差速空间。否则单轮到顶会强制压低两侧倍率，
         * 探头一回到中央又重新加速。只在有可信反馈的圆弧段使用。
         * 预算小于实际轮令时仍按实际峰值限幅，不能丢掉急弯所需的轮速比。 */
        if (mode == PACE_SMALL_LOOP) {
            uint32_t budget = SMALL_LOOP_SPEED + SMALL_LOOP_INNER_DIFF;
            /* 过 X 口时，两个轮子先一起从285收至228。每收回4个前进单位，
             * 就多让出1个单位给后面的弯，避免在入口第一拍突然压低倍率。 */
            if (left == right && left > SMALL_LOOP_SPEED)
                budget -= (left - SMALL_LOOP_SPEED) / 4;
            else if (left > 0 && right > 0 && left + right < 2 * SMALL_LOOP_SPEED)
                budget = (left + right) / 2 + SMALL_LOOP_INNER_DIFF;  /* 斜入时只给当前前进量预留轮差。 */
            if (peak < budget) peak = budget;
        }
        if (mode == PACE_RING && peak < BASE_SPEED_ALIGN + RING_RESERVE)
            peak = BASE_SPEED_ALIGN + RING_RESERVE;
        if (peak * scale > limit * ONE_Q8) scale = limit * ONE_Q8 / peak;  /* 外轮到顶，两侧一起缩放，保持半径。 */
    }
    /* 断帧会撤销一切额外提速，但保留已经测出的限速值，防止快车反而加速。 */
    if (PACE_ENABLE && p->gain_milli && mode != PACE_STANDARD && left + right > 0) {
        /* 出岛时原控制器会叠加巡航量。对两侧用同一系数限速，
         * 既保护短直道末端，又不把差速转弯截成两侧等速。 */
        uint32_t ceiling = road * 2000u * ONE_Q8 /
            ((uint32_t)(left + right) * p->gain_milli);
        if (p->valid_motion && left > 0 && right > 0 && mode != PACE_AVOID) {
            /* 只给向前的加速度设限。转向时允许两轮立即拉开差值，
             * 丢线或制动时也不必经过按时间慢慢降速的过程。 */
            int32_t before = p->left + p->right;
            uint32_t rise = (uint32_t)(before > 0 ? before : 0) +
                            PACE_RISE_MM_S * 2000u / p->gain_milli;
            uint32_t ramp = rise * ONE_Q8 / (uint32_t)(left + right);
            if (ramp < ceiling) ceiling = ramp;
        }
        if (scale > ceiling) scale = ceiling;
    }
    if (PACE_ENABLE && p->gain_milli &&
        (mode == PACE_BEND || mode == PACE_RING_LEAD || gap)) {
        /* 电机有延迟时，车头扫过中央后仍会沿原方向继续转。
         * 限制过大的角速度，减小左右来回扫线。稳态弧线的两轮比例不变。 */
        uint32_t difference = magnitude(right - left);
        if (difference) {
            uint32_t yaw_limit = PACE_YAW_DIFF_MM_S * 1000u * ONE_Q8 /
                (difference * p->gain_milli);
            if (scale > yaw_limit) scale = yaw_limit;
        }
    }
    /* 未完成标定也要在分叉前收速，保持原左右轮比例。 */
    if (PACE_ENABLE && !p->gain_milli && road <= PACE_FORK_MM_S &&
        left + right > (int32_t)(2u * road)) {
        uint32_t entry = 2u * road * ONE_Q8 / (uint32_t)(left + right);
        if (scale > entry) scale = entry;
    }
    if (PACE_ENABLE && p->gain_milli && peak && mode == PACE_AVOID) {
        /* 起步经过一段静止期，编码器尚未报告运动。仍按已学到的系数限制首次给油。
         * 只限制增加，不延迟停车、收油或急停，不改变目标两轮的比例。 */
        uint32_t previous = magnitude(p->left) > magnitude(p->right) ? magnitude(p->left) : magnitude(p->right);
        uint32_t max_next = previous + PACE_AVOID_RISE_MM_S * 1000u / p->gain_milli;
        if (scale * peak > max_next * ONE_Q8) scale = max_next * ONE_Q8 / peak;
    }
    if (p->fade_ticks && scale > ONE_Q8) {
        /* 均分剩余的倍率差。超时前最后一拍等于1倍，期间不能再加速。 */
        uint32_t extra = old > ONE_Q8 ? old - ONE_Q8 : 0u;
        uint32_t cap = ONE_Q8 + extra * (p->fade_ticks - 1u) / p->fade_ticks;
        if (scale > cap) scale = cap;
    }
    p->scale_q8 = (uint16_t)scale;  /* 保存本拍实际倍率，供下拍平滑过渡。 */
    p->left = (int16_t)((int32_t)left * (int32_t)scale / 256);  /* 有符号乘法保证反转方向不变。 */
    p->right = (int16_t)((int32_t)right * (int32_t)scale / 256);
    p->steady = (mode == PACE_STRAIGHT || mode == PACE_CONNECTOR) &&
        p->left >= 170 && p->right >= 170 && magnitude(p->left - p->right) <= 35u;
    if (!p->steady) p->learning = 0u;  /* 两帧之间即使短暂入弯，也要丢弃整段样本。 */
}

uint32_t pace_elapsed_ms(const pace_t *p, uint32_t now)
{
    return p->started ? (now - p->start_tick) * CONTROL_PERIOD_MS : 0u;  /* 直接取系统拍差，主循环漏拍不会少计时。 */
}
