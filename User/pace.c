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
        p->learn_cmd = (uint16_t)mean;  /* 等待期间可能补齐了末几格轮令，用测量开始时的值计算G。 */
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
        dl * 4u > dr * 5u || dr * 4u > dl * 5u) {
        p->learning = 0u;  /* 单轮不动或跳变时，重新从稳定等待开始。 */
        return;
    }

    /* v = 两轮平均脉冲 × 轮周 ÷ 每圈脉冲 ÷ 秒数。
     * 再除以实际轮令，结果放大1000保存。仅在标定时执行64位除法。 */
    gain = (uint32_t)((uint64_t)(dl + dr) * WHEEL_CIRCUMFERENCE_MM_Q * 1000000u /
        (2ull * ENCODER_COUNTS_PER_WHEEL_REV * dt * p->learn_cmd));
    if (gain < PACE_GAIN_MIN || gain > PACE_GAIN_MAX ||
        (p->gain_milli && ((p->forward_l && sign_l != p->forward_l) ||
                           (p->forward_r && sign_r != p->forward_r)))) {
        p->learning = 0u;
        return;
    }
    /* 偶发大计数可能令 G 偏高，导致车速落到旧的标定门槛以下。只有连续三个
     * 双轮同向、增益互相接近的完整窗口，才允许纠正明显偏高的 G。以此为证据，
     * 每次最多下调四分之一，实际轮令仍受每拍加速限制。 */
    if (gain * 4u < p->gain_milli * 3u) {
        if (p->learning == 2u || gain * 10u < p->candidate_gain * 9u ||
            gain * 9u > p->candidate_gain * 10u) {
            p->candidate_gain = (uint16_t)gain;
            p->learning = 3u;
            return;
        }
        if (gain > p->candidate_gain) p->candidate_gain = (uint16_t)gain;
        if (p->learning == 3u) {
            p->learning = 4u;
            return;
        }
        p->gain_milli = (uint16_t)((3u * p->gain_milli + 3u) / 4u);
        p->learning = 2u;
        return;
    }
    p->learning = 2u;
    p->forward_l = sign_l; p->forward_r = sign_r;  /* 只有双轮速度合理的直行才可辨识各侧的计数方向。 */
    if (!p->gain_milli) p->first_gain_ms = pace_elapsed_ms(p, now);  /* 只记录第一次，以后更新G不改这个时间。 */
    if (!p->gain_milli || gain > p->gain_milli)
        p->gain_milli = (uint16_t)gain;  /* 车比预计快时，立即修正，防止再加速。 */
    else if (gain * 4u >= p->gain_milli * 3u && mean < DRIVER_COMMAND_LIMIT * 4u / 5u)
        p->gain_milli = (uint16_t)((7u * p->gain_milli + gain + 4u) / 8u);  /* 只慢慢补偿电量变化，不追逐饱和或打滑。 */
}

void pace_sample(pace_t *p, uint32_t now, uint32_t frame, uint32_t fl, uint32_t fr)
{
    uint32_t dt = (now - p->sample_tick) * CONTROL_PERIOD_MS;  /* 同一帧被多次读取不能视为多次测速。 */
    uint32_t dl, dr;
    if (dt > PACE_STALE_MS) {
        if (p->valid_motion && (p->left || p->right) && p->stale_events < 65535u)
            p->stale_events++;  /* 下降沿计一次，避免把断帧的每一拍都算作新故障。 */
        p->valid_motion = 0u;  /* 编码器长时间没有更新，标记运动反馈失效。 */
        p->learning = 0u;  /* 恢复后重新建立窗口，不能把缺帧时间当成慢车。 */
    }
    /* 保留上次可信的速度上限。等新帧时不切倍率，防止反复收油、给油。 */
    if (frame == p->frame) return;
    dl = wheel_delta(fl, p->prev_l); dr = wheel_delta(fr, p->prev_r);  /* 用相邻有效帧的轮程检查异常。 */
    p->frame = frame; p->sample_tick = now;  /* 记录新帧序号和到达节拍。 */
    p->valid_motion = dt && dt <= PACE_STALE_MS &&
        dl <= 18u * dt + 30u && dr <= 18u * dt + 30u &&
        (dl >= 3u || dr >= 3u);  /* 静止、计数复位和跳帧不算有效运动。 */
    if (p->steady && (dl < 3u || dr < 3u)) p->valid_motion = 0u;  /* 匀速直道上单侧无进展时也判为反馈无效。 */
    /* 方向只需连续两帧一致的双轮正走数据。完整速度标定需要更长的匀速段。
     * 这里不设置 gain_milli，不能仅凭方向投票确定实际车速。 */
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
        /* 只累计同一侧偏移。从左二扫到右二时开始新窗口，防止把来回
         * 两次很短的偏移相加，误触发持续偏航减速。是否与中央同时亮不影响方向。 */
        if (!(p->edge_mask & (sign > 0 ? 2u : 8u))) p->trim_ticks = 0u;
        p->edge_mask = mask;
        if (p->trim_ticks < 255u) p->trim_ticks++;
        if (p->trim_ticks <= 80u / CONTROL_PERIOD_MS && mean >= 180 && diff >= -60 && diff <= 60) {
            wanted = sign * ((mask & 4u) ? 15 : 30);  /* 短偏先轻推，持续超过80 ms再按弯道力度纠偏。 */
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
        /* 轮子和底盘需要时间建立角速度。先让外沿差速生效，持续同侧 320 ms
         * 仍未找回内侧探头，才交给急转。换侧、回中和停车均不等待。 */
        if (p->edge_ticks >= 320u / CONTROL_PERIOD_MS) return;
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
        speed = RING_CRUISE_SPEED;
        wanted = (int16_t)((speed * AVOID_TRACK_MM + radius) / (2u * radius));
        /* 只有右二看见线时先收掉一半基础差速。若它看见的是后方直线，
         * 车头仍保持弧度。确认进入出环分支后，由该分支单独控制。 */
        if (mask == 8u)
            wanted = (int16_t)((speed * AVOID_TRACK_MM + radius * 2u) / (4u * radius));
        else if (mask != 4u)
            wanted += sign * ((mask & 17u) ? 78 : (mask & 4u) ? 19 : 38) * speed / BASE_SPEED_ALIGN;
    } else if (mask == 4u) {
        wanted = 0;  /* 已居中，迅速消除旧差速。 */
    } else {
        if (mask & 17u) {
            /* 还同时压着内侧时，均速分两级收下去，减少外沿反复亮灭引起的顿挫。 */
            limit = (mask == 1u || mask == 16u) ? 182 : 198;
            wanted = (mask == 1u || mask == 16u) ? 158 : 133;
        } else if (mask & 4u) {
            limit = 280;
            wanted = 49;  /* 仅偏半格。 */
        } else {
            limit = 232;
            wanted = 90;  /* 相邻内侧单路见黑。 */
        }
        /* 从轻微偏移进入持续纠偏时，先保住前进量。只有外沿压线才需要快速减速。 */
        if (mean > limit) {
            int16_t fall = (mask & 17u) ? 12 : 8;
            mean = mean - limit > fall ? mean - fall : limit;
        }
        else if (speed > mean) mean = speed > mean + 7 ? mean + 7 : speed;
        if ((mask & 17u) && mean > limit && mean < limit + 7) mean = limit;
        if (wanted > mean - ROAD_INNER_MIN) wanted = mean > ROAD_INNER_MIN ? mean - ROAD_INNER_MIN : 0;
        wanted *= sign;
        speed = mean;
    }
    /* 同一条圆弧上，中央与左二来回交替时不能一拍就改变大半个转向量。
     * 普通路段的内侧探头同样分拍调整，外沿和紧急换向仍能快速纠偏。 */
    {
        int16_t step = 24;  /* 偏到最外侧，优先尽快纠偏。 */
        if (!(mask & 17u) && (ring || diff * wanted >= 0))
            step = 14;  /* 稳定跟弧或同侧细调。过小会让真实弧线频繁扫出探头。 */
        /* 从左二回到中央时分几拍卸掉附加转向，最终保留圆弧基础差速。
         * 右偏或仍在急转时按原速度回正，避免拖着过大的旧轮差继续转。 */
        if (ring && mask == 4u && diff > wanted && diff <= wanted + 40)
            step = 5;
        if (wanted > diff + step) diff += step;
        else if (wanted < diff - step) diff -= step;
        else diff = wanted;
    }
    /* 入环急转末段可能仍有一只轮在反转。此时双轮同向的限速斜坡还
     * 没有接管。先让平均轮令从上一拍接续，再分别恢复内外轮。 */
    if (ring && (diff >= speed || diff <= -speed) &&
        speed > mean + (int16_t)PACE_STEP_COMMAND)
        speed = mean + (int16_t)PACE_STEP_COMMAND;
    *left = speed - diff; *right = speed + diff;  /* 恢复轮令，外侧增加的量等于内侧减少的量。 */
}

/* 把速度上限换成轮令上限。只有车速确实过快才降低指令。
 * 例如 G=320、平均轮令 285，估速约 91 mm/s。更快的底盘还要服从道路限速。 */
static uint32_t forward_limit(const pace_t *p, uint32_t speed, uint8_t cm)
{
    uint32_t limit = p->gain_milli ? PACE_MEAN_COMMAND :
        (p->launch_line && p->valid_motion ? PACE_LAUNCH_COMMAND : PACE_LEARN_COMMAND);
    if (p->gain_milli) {
        uint32_t measured = speed * 1000u / p->gain_milli;
        if (measured < limit) limit = measured;
    } else if (speed <= PACE_FORK_MM_S && speed < limit) {
        /* 未标定且临近分叉时保守按G=1000换算，避免套用快直道的轮令。 */
        limit = speed;
    }
    if (cm && cm < PACE_APPROACH_CM + 10u) {
        /* 慢车达不到上面的物理限速，仍要在22厘米前逐渐接近复核轮令110。 */
        uint32_t margin = cm > OBSTACLE_STOP_CM ? cm - OBSTACLE_STOP_CM : 0u;
        uint32_t near_limit = AVOID_CONFIRM_SPEED + margin * 9u;
        if (near_limit < limit) limit = near_limit;
    }
    return limit;
}

/* 只调转向，不重算车速。先等比例限速，再对已经换算好的两轮做等量反向调整。
 * 一侧加 k、另一侧减 k，轮令之和不变，轮令之差改变 2k。直接用整格计算，
 * 不把奇数和拆成两个整数均值，以免轮速在相邻两格之间跳动。 */
static void smooth_steer(pace_t *p, int16_t old_l, int16_t old_r, uint8_t step)
{
    int16_t delta, gap, keep;
    if (!step || p->left + p->right <= 0) return;  /* 停车和原地回扫直接执行。 */
    delta = (p->right - p->left) - (old_r - old_l);  /* 新旧转向之差，正号为增加左转。 */
    /* 内轮已经反转时优先向前恢复，防止过弯后仍携带旧方向冲过中线。
     * 只加快撤销反转，不加快建立新方向。 */
    if ((old_l < 0 && delta < 0) || (old_r < 0 && delta > 0))
        step = STEER_EDGE_STEP;
    gap = (int16_t)(magnitude(delta) / 2u);  /* 两侧各改一半。奇偶性不同会留下半格。 */
    if (gap <= 2) return;  /* 很小的余量直接消掉，防止舍入后不能回正。 */
    if (gap > step * 2) keep = gap - step;  /* 大变化分拍完成。 */
    else keep = gap / 2;  /* 接近目标后，每拍收掉一半余量，及时回正。 */
    if (delta < 0) keep = -keep;  /* 左右镜像使用同一条曲线。 */
    /* keep 为正时左轮加速、右轮减速。右轮下限取上一拍、目标和正转最小值中的最小值。
     * keep 为负时交换左右。若平均速度也在急降，优先守住方向和单轮上限。 */
    if (keep > 0) {
        int16_t floor_r = old_r < 1 ? old_r : 1;
        if (floor_r > p->right) floor_r = p->right;
        if (keep > p->right - floor_r) keep = p->right - floor_r;
    } else {
        int16_t floor_l = old_l < 1 ? old_l : 1;
        if (floor_l > p->left) floor_l = p->left;
        if (keep < floor_l - p->left) keep = floor_l - p->left;
    }
    if (keep > DRIVER_COMMAND_LIMIT - p->left) keep = DRIVER_COMMAND_LIMIT - p->left;
    if (keep < p->right - DRIVER_COMMAND_LIMIT) keep = p->right - DRIVER_COMMAND_LIMIT;
    p->left += keep;
    p->right -= keep;
}

void pace_drive(pace_t *p, uint32_t now, pace_mode_t mode, int16_t left, int16_t right)
{
    uint32_t peak = magnitude(left) > magnitude(right) ? magnitude(left) : magnitude(right);
    uint32_t scale = ONE_Q8;  /* 256表示保留原轮令，普通循迹只会减小此值。 */
    uint32_t cap = p->road_limit ? p->road_limit : PACE_ROAD_MM_S;
    int32_t sum = left + right;       /* 目标前进量的两倍，差速部分在这里抵消。 */
    int16_t old_l = p->left, old_r = p->right;  /* 保留上拍左右轮令，供本拍平滑转向。 */
    int32_t prev = p->left + p->right;
    uint8_t cm = p->approach_cm;
    p->road_limit = 0u;
    p->approach_cm = 0u;  /* 路段、测距约束只对本拍有效，不能带入下一个动作。 */

    if (peak && !p->started) {
        p->start_tick = now;
        p->started = 1u;  /* 从第一次非零轮令计时，包含途中等待。 */
    }
    if (peak && mode != PACE_STANDARD) {
        if (mode == PACE_AVOID && p->gain_milli &&
            now - p->sample_tick <= PACE_STALE_MS / CONTROL_PERIOD_MS) {
            /* 低速车原地转向需要克服静摩擦。只在避障阶段允许小幅补偿。 */
            scale = PACE_AVOID_GAIN * ONE_Q8 / p->gain_milli;
            if (scale < ONE_Q8) scale = ONE_Q8;
            if (scale > PACE_AVOID_MAX_Q8) scale = PACE_AVOID_MAX_Q8;
        }
        if (sum > 0) {
            uint32_t limit = forward_limit(p, cap, cm);
            if (mode != PACE_AVOID && left > 0 && right > 0) {
                uint32_t last = prev > 0 ? (uint32_t)prev / 2u : 0u;
                uint32_t rise = mode == PACE_STRAIGHT ? PACE_CRUISE_STEP : PACE_STEP_COMMAND;
                /* 以实发均值接续下个路段，避免一个探头变化就重新起步。
                 * 仅平滑上限自身的变化，原控制器主动减速和急停始终能直接执行。 */
                if (!cm && (mode != PACE_GAP || p->launch_gap) &&
                    last > limit + PACE_STEP_COMMAND)
                    limit = last - PACE_STEP_COMMAND;
                /* 第一帧回波有时来自近处，沿用原有目标，逐拍衔接临近障碍的速度。 */
                if (cm > OBSTACLE_STOP_CM && last > limit + 16u) limit = last - 16u;
                if (limit > last + rise) limit = last + rise;
                if (p->launch_gap && last && limit > last) limit = last;  /* 漏线时只允许保持或收速。 */
            }
            /* 两侧同时缩放，不能把外轮单独削平，否则实际转弯半径会变大。 */
            if (scale * (uint32_t)sum > limit * 2u * ONE_Q8) {
                scale = limit * 2u * ONE_Q8 / (uint32_t)sum;
                /* Q8和轮令连续向下取整会把发车的5格加速折成3～4格，漏线时
                 * 反复用上一拍作上限还会每拍掉一格。仅在两轮等速且不超限时补偿。
                 * 到达标定匀速段就沿用普通缩放，避免过十字时切换两种舍入方式。 */
                if (left == right && (p->launch_gap ||
                    (p->launch_line && mode == PACE_STRAIGHT &&
                     cap == PACE_ROAD_MM_S && limit < PACE_LEARN_COMMAND)) &&
                    (scale + 1u) * (uint32_t)left / ONE_Q8 <= limit)
                    scale++;
            }
        }
        if (mode == PACE_AVOID) {
            uint32_t previous = magnitude(p->left) > magnitude(p->right) ? magnitude(p->left) : magnitude(p->right);
            uint32_t next = previous + (sum == 0 && peak <= AVOID_PIVOT_SPEED ?
                                      PACE_PIVOT_STEP : PACE_AVOID_STEP);  /* 原地转向慢起，故障助力仍能快速生效。 */
            if (scale * peak > next * ONE_Q8) scale = next * ONE_Q8 / peak;
        }
    }
    /* 目标是零时不经过任何过渡。正负指令均使用同一有符号换算。 */
    p->scale_q8 = (uint16_t)scale;
    p->left = (int16_t)((int32_t)left * (int32_t)scale / 256);
    p->right = (int16_t)((int32_t)right * (int32_t)scale / 256);
    if (mode == PACE_FOLLOW || mode == PACE_STRAIGHT || mode == PACE_GAP)
        smooth_steer(p, old_l, old_r, p->steer_step);  /* 标定和记录都使用最终轮令。 */
    p->steer_step = 0u;  /* 下一拍重新决定。急停、避障不能沿用普通循迹的余量。 */
    /* 起步必须先达到标定轮令。已经标定后，平均轮令较低的匀速直道也可复核 G。 */
    {
        int16_t min_cmd = p->gain_milli ? (int16_t)(PACE_ROAD_MM_S * 1000u / PACE_GAIN_MAX) - 8 : 145;
        p->steady = mode == PACE_STRAIGHT && p->left >= min_cmd && p->right >= min_cmd &&
                    magnitude(p->left - p->right) <= 35u;
    }
    if (p->launch_line && p->left > 0 && p->right > 0) {
        /* 未标定过下十字后平均轮令只有约104，永远达不到上面两侧各145的门槛。
         * 在接近当前限速值时开始等电机稳定，允许的8格偏差与 learn_speed 一致。
         * 左右轮令偏离均值各不超过15%，脉冲仍须通过 learn_speed 的双轮一致性检查。 */
        uint32_t mean = (uint32_t)(p->left + p->right) / 2u;
        uint32_t target = cap == PACE_FORK_MM_S ? cap :
                          (p->valid_motion ? PACE_LAUNCH_COMMAND : PACE_LEARN_COMMAND);
        p->steady = mean + 8u >= target && mean <= target &&
                    magnitude(p->left - p->right) * 10u <= mean * 3u;
    }
    p->launch_line = p->launch_gap = 0u;  /* 每拍重新核实路段，不能把起步许可带入弯道或避障。 */
    if (!p->steady) p->learning = 0u;  /* 入弯后丢弃未完成的标定窗口。 */
}

uint32_t pace_elapsed_ms(const pace_t *p, uint32_t now)
{
    return p->started ? (now - p->start_tick) * CONTROL_PERIOD_MS : 0u;  /* 直接取系统拍差，主循环漏拍不会少计时。 */
}
