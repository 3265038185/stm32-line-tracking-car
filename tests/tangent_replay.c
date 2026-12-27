/*
 * 按左右轮的实际串口轮令积分，模拟“穿下十字、进环、绕一圈、出环、上直道”。
 * 只把探头位图和编码器帧交给固件，不按固件阶段移动胶带，也不强制切换控制状态。
 * 单位为 mm、s、rad。命令行实例见「提速与计时.md」。
 */
#define LAP_REPLAY
#include "track_replay.c"

static double radius, half_width, height;

/* 直线 y=0，十字 x=-490，圆心在 (0, radius+height)。胶带允许几毫米拼接误差。 */
static double distance_to_tape(double x, double y)
{
    double circle = fabs(hypot(x, y - radius - height) - radius);
    return fmin(fmin(fabs(y), circle), fabs(x + 490.0));
}

int main(int argc, char **argv)
{
    const double h = CONTROL_PERIOD_MS / 1000.0;
    const double count = (double)ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
    double x = -900, y = 0, yaw = 0, vl = 0, vr = 0, pl = 0, pr = 0;
    double gain, lag, bias, alpha, error;
    double scale = 1.0, skew = 0, start = 4.90, width = 0.06;
    double entry_x = -9999, exit_x = -9999, max_y = 0, max_error = 0;
    unsigned tick, last = 0, blanks = 0, missed = 0, previous = 0, max_step = 0;
    int phase, drop, noise = 0, done = 0;
    int pulse = 0, skip = 0, injected = 0, remaining = 0;
    /* rear 模拟后方直线先擦过右一、再扫过右二，接着重新露出圆弧。
     * 只改变前排光电位图，轮速、里程、切点位置均由原模型计算。 */
    int trace = argc > 1 && !strcmp(argv[argc-1], "trace");
    int rear = argc > 1 + trace && !strcmp(argv[argc-1-trace], "rear");
    const char *prior_label = NULL;

    argc -= trace + rear;
    if (argc != 9 && argc != 12 && argc != 14 && argc != 15) return 2;
    gain = atof(argv[1]); lag = atof(argv[2]); radius = atof(argv[3]);
    half_width = atof(argv[4]); height = atof(argv[5]); bias = atof(argv[6]);
    drop = atoi(argv[7]); phase = atoi(argv[8]);
    if (argc >= 12) {
        /* 比例误差同时影响两轮，skew 模拟两侧脉冲数的相反偏差。 */
        scale = atof(argv[9]); skew = atof(argv[10]); noise = atoi(argv[11]);
    }
    if (argc == 14) { start = atof(argv[12]); width = atof(argv[13]); }
    if (argc == 15) {
        /* 以控制拍数限制一次干扰，不让车头偏航改变干扰持续时间。
         * 可同时丢掉一个编码器包，下一帧仍为真实累计行程。 */
        start = atof(argv[12]); pulse = atoi(argv[13]); skip = atoi(argv[14]);
        if (pulse < 1 || pulse > 100 || (skip != 0 && skip != 1)) return 2;
    }
    if (gain <= 0 || lag < 0 || radius <= 0 || half_width <= 0 || phase < 0 || phase >= 10 ||
        drop < 0 || fabs(bias) >= 1 || fabs(skew) >= 1 || scale <= 0 ||
        noise < 0 || noise > 31 || width < 0) return 2;

    alpha = h / (lag + h);
    pid_init(&g_car.pid);
    track_init(&g_car.track);
    avoid_init(&g_car.avoid);
    for (tick = 0; tick < 16000; tick++) {
        unsigned i, f = 0, m = 0, route;
        int left = wheel[0], right = wheel[1];
        double ds, da, c, s, fx, fy;

        /* 一阶电机响应与差速运动学。传感器看到的是惯性和偏航之后的位置。 */
        vl += alpha * (left * gain * (1 + bias) - vl);
        vr += alpha * (right * gain * (1 - bias) - vr);
        ds = (vl + vr) * h * 0.5;
        da = (vr - vl) * h / AVOID_TRACK_MM;
        x += ds * cos(yaw + da*0.5);
        y += ds * sin(yaw + da*0.5);
        yaw += da;
        pl += vl * h * count * scale * (1 + skew);
        pr += vr * h * count * scale * (1 - skew);
        if (pulse && !injected && yaw >= start) {
            injected = 1;
            remaining = pulse;
        }
        if (tick % 10 == (unsigned)phase && injected && skip) {
            skip = 0;
        } else if (tick % 10 == (unsigned)phase) {
            s_encoder_total[AT8236_CH_FL] = s_encoder_total[AT8236_CH_RL] = (int32_t)pl;
            s_encoder_total[AT8236_CH_FR] = s_encoder_total[AT8236_CH_RR] = (int32_t)pr;
            total_frame++;
        }

        /* 中排在底盘中心，前排在其前方。15 mm 是仿真假设的相邻探头间距。 */
        c = cos(yaw); s = sin(yaw);
        fx = x + SENSOR_ROW_GAP_MM * c;
        fy = y + SENSOR_ROW_GAP_MM * s;
        for (i = 0; i < 5; ++i) {
            double offset = (2.0 - i) * 15;
            if (distance_to_tape(fx - offset*s, fy + offset*c) <= half_width) f |= 1u << i;
        }
        for (i = 0; i < 4; ++i) {
            double offset = (1.5 - i) * 15;
            if (distance_to_tape(x - offset*s, y + offset*c) <= half_width) m |= 1u << i;
        }
        if (drop && tick % (unsigned)drop == 0) f = 0;
        if (remaining > 0) {
            f = (unsigned)noise;
            remaining--;
        } else if (!pulse && noise && yaw > start && yaw < start + width) f = (unsigned)noise;
        if (rear && yaw > 4.90 && yaw < 5.10)
            f = yaw < 4.98 ? 20u : yaw < 5.04 ? 28u : 12u;
        run(f, m, 1);

        /* 仅验收时读取阶段，记录进出点、最大偏离、最长空白和最大单轮跳变。 */
        route = stage();
        if (route == 4 && last != 4) entry_x = fx;
        if (route == 5 && last == 4) exit_x = fx;
        if (y > max_y) max_y = y;
        if (route == 4 || route == 5) {
            error = distance_to_tape(x, y);
            if (error > max_error) max_error = error;
        }
        if (!f) {
            if (++blanks > missed) missed = blanks;
        } else blanks = 0;
        if (!message) {
            unsigned dl = (unsigned)abs(left - wheel[0]), dr = (unsigned)abs(right - wheel[1]);
            if (dl > max_step) max_step = dl;
            if (dr > max_step) max_step = dr;
        }
        if (trace && (route != last || prior_label != ring_label || f != previous || tick % 100 == 0))
            printf("t%.2f x%.1f y%.1f a%.3f fx%.1f fy%.1f f%02u m%02u R%u %s L%d R%d\n",
                   tick*h, x, y, yaw, fx, fy, f, m, route, ring_label ? ring_label : "-", wheel[0], wheel[1]);
        last = route; prior_label = ring_label; previous = f;
        if (message || yaw > 7.1 || yaw < -0.9 || max_error > 100) break;
        if (x > 425 && y < radius*0.5) { done = 1; break; }
    }
    printf("t=%.2f done=%d R%u entry=%.1f exit=%.1f top=%.1f pk=%.1f gap=%u x=%.1f y=%.1f yaw=%.3f step=%u %s\n",
           tick*h, done, last, entry_x, exit_x, max_y, max_error, missed, x, y, yaw, max_step, message ? message : "-");
    /* 直接抄直路、提前切出、绕第二圈、车头偏航或车身仍在圆弧上都判失败。 */
    if (pulse && (!injected || remaining || skip)) return 1;
    /* 单拍轮令若跳过全量程的 10%，即使没有脱线也要暴露给调试者。 */
    if (max_step > DRIVER_COMMAND_LIMIT / 10u) return 1;
    return !done || last != 5 || max_y < 1.75*radius || max_error > 80 || fabs(yaw - 6.283185) > 0.3 ||
           fabs(y) > 25 || entry_x < 0 || exit_x < -radius*0.35 || exit_x > radius*0.65;
}
