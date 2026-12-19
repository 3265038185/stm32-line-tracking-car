/*
 * 主机端计时回放。复用正式 SysTick、路线控制器、AT8236 文字命令和停车逻辑。
 * 普通路段按轮程注入线形，不能据此证明轮胎在真实转弯中不会打滑。
 * 绕障区单独用差速运动学计算姿态，再从姿态求探头位图和超声回波。
 * 参数依次为轮速系数、普通编码器间隔(拍)、电机响应时间(秒)、回包起始相位。
 */
#define LAP_REPLAY
#include "track_replay.c"

static double gain, lag, speed_l, speed_r, pulses_l, pulses_r;
static int period, shift, trace;
static unsigned start_at, query_at;
static double max_speed, closest = 1e6;
static unsigned phase_ticks[10];
static double x, y, angle;

/* 只观察驱动板收到的轮令，不把这些数写回控制器。每段位置按 line_at 和
 * short_x 的赛道坐标固定，防止不同版本的阶段切换时刻不同而遗漏跳变。 */
static int peak_steps[4];
static void watch_commands(double s)
{
    static int previous[2];
    static const int bounds[4][2]={{805,1280},{2700,3400},{6500,6850},{7760,8100}};
    int i,side;
    for (side=0; side<2; ++side) {
        int step=abs(wheel[side]-previous[side]);  /* 相邻两个10 ms控制拍的单侧指令差。 */
        for (i=0; i<4; ++i)
            if (s>=bounds[i][0] && s<bounds[i][1] && step>peak_steps[i])
                peak_steps[i]=step;
        previous[side]=wheel[side];  /* 也保留观察区之外的上一拍，才不会漏掉入口第一拍。 */
    }
}

static void sample_encoders(double dl, double dr)
{
    double k = (double)ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
    pulses_l += dl * k; pulses_r += dr * k;  /* 保留不足一个脉冲的小数，避免低速时里程被截掉。 */
#ifdef REPLAY_SERVO
    /* 复用固件的查询调度，上一拍发起的查询在本拍控制前到达。
     * 转向时速度命令可能占用串口，实际查询不保证恰好每100 ms一次。 */
    if (!encoder_query_due(g_control_ticks, query_at)) return;
    query_at = g_control_ticks;
#else
    if (g_control_ticks < query_at) return;
    query_at = g_control_ticks + ((finish_approach || g_car.track.phase == END_DRIVE) ? 2 : period);
#endif
    s_encoder_total[AT8236_CH_FL] = s_encoder_total[AT8236_CH_RL] = (int32_t)pulses_l;
    s_encoder_total[AT8236_CH_FR] = s_encoder_total[AT8236_CH_RR] = (int32_t)pulses_r;
    total_frame++;  /* 只在新回包到来时推进帧序号。 */
}

static int echo_at(double ray)
{
    int cm;
    for (cm = 2; cm <= 100; cm++) {
        double px = x + 5*cos(angle) + cm*10*cos(ray);
        double py = y + 5*sin(angle) + cm*10*sin(ray);
        if (fabs(px - 800) <= 10 && py >= -150 && py <= 100) return cm;
    }
    return 0;  /* 无回波与没有新测量(-1)分开。 */
}

static void obstacle_tick(double ds, double da, int *front, int *mid)
{
    int j;
    double dx, dy;
    x += ds * cos(angle + da/2); y += ds * sin(angle + da/2);
    angle += da;
    dx = fmax(0, fabs(x-800)-10); dy = fmax(0, fmax(y-100,-150-y));
    if (hypot(dx,dy) < closest) closest = hypot(dx,dy);  /* 中心离障碍物边界的最短距离。 */
    *front = *mid = 0;
    for (j=0; j<5; j++)
        if (fabs(y+SENSOR_ROW_GAP_MM*sin(angle)+(2-j)*15*cos(angle)) <= 6) *front |= 1<<j;
    for (j=0; j<4; j++)
        if (fabs(y+(1.5-j)*15*cos(angle)) <= 6) *mid |= 1<<j;
#ifdef REPLAY_SERVO
    {
        /* 按发射时探头朝向生成回波，近距离下一拍完成，超时按40 ms计。
         * 必须等上一次收到或超时，才能把零距离交给真实的舵机判据。 */
        static unsigned ready_at;
        static int pending_cm;
        if (ready_at && g_control_ticks == ready_at) {
            next_echo = (int16_t)pending_cm;
            measured_cm = (uint16_t)pending_cm;
            ready_at = 0;
        }
        if (g_control_ticks % 7u == (unsigned)shift) {
            double deg = (int)servo_get_angle() - (int)SERVO_FRONT_DEG;
            pending_cm = echo_at(angle + deg * 3.14159265 / 180.0);
            ready_at = g_control_ticks + (pending_cm ? 1u : 4u);
        }
    }
#else
    if (g_control_ticks%7 == 0) next_echo = echo_at(angle);  /* 70 ms一次正前方测距。 */
    if ((g_car.avoid.state == AVOID_PARALLEL || g_car.avoid.state == AVOID_BYPASS) &&
        g_control_ticks%40 == 0) {
        int deg, min = 100;
        for (deg=SERVO_SWEEP_LOW_DEG;deg<=SERVO_SWEEP_LOW_DEG+SERVO_SWEEP_STEP_DEG;deg+=10) {
            int cm = echo_at(angle + (deg-(int)SERVO_FRONT_DEG)*3.14159265/180);
            if (cm && cm < min) min = cm;
        }
        g_car.avoid.sweep_cycle_min_cm = min;
        g_car.avoid.sweep_cycle_done = 1;  /* 本模型每400 ms给出右侧扫描结果。 */
    }
#endif
}

/* 按假设的赛段长度排列各次交点，不读固件的 route 值来决定何时给出口。 */
static int line_at(double s, int *mid)
{
    int front = 4;
    *mid = 6;
    if (s>=405 && s<425) return 31;           /* 第一次穿越下十字。 */
    if (s>=900 && s<935) return 5;            /* 环岛前，第一分叉直行。 */
    if (s>=1050 && s<1090) return 5;          /* 第二分叉左转进入。 */
    if (s>=1090 && s<2850) {
        int phase = (int)(s-1090)%75;
        if (phase < 22) {front = 6; *mid = 2;}
        else if (phase < 31) front = 2;       /* 在圆弧上间歇偏向左二。 */
    } else if (s>=2850 && s<2890) return 18;  /* 后方直线的分叉，必须留在环内。 */
    else if (s>=2890 && s<3060) front = 2;    /* 两分叉间的单线。 */
    else if (s>=3060 && s<3090) return 18;    /* 切点出口。 */
    else if ((s>=3700 && s<3936) || (s>=5336 && s<5572)) {
        front = (int)s%50 < 25 ? 2 : 6;      /* 两段约150 mm半径的90度弯。 */
        *mid = 2;
    } else if (s>=6660 && s<7940) {
        int phase = (int)(s-6660)%72;
        if (phase < 18) front = 8;
        else if (phase < 38) front = 12;      /* 左上小圈右转。 */
    } else if (s>=8090 && s<8750 && (int)s%110<36)
        front = s<8400 ? 8 : 2;              /* 返程弧段。 */
    else if (s>=9000 && s<9020) return 31;    /* 第二次穿越下十字。 */
    else if (s>=9200 && s<9300) return 31;    /* 停止区域。 */
    return front;
}

int main(int argc, char **argv)
{
    double s = 0, h = CONTROL_PERIOD_MS / 1000.0;
    unsigned tick;
    int in=0, out=0, avoiding=0, done=0, started=0;
    unsigned last_stage=0, last_avoid=0;
    gain = argc>1 ? atof(argv[1]) : 0.34;
    period = argc>2 ? atoi(argv[2]) : 10;
    lag = argc>3 ? atof(argv[3]) : 0;
    shift = argc>4 ? atoi(argv[4]) : 0;
    if (gain <= 0 || lag < 0 || period <= 0 || shift < 0) return 2;  /* 不允许无效测试参数。 */
    trace = argc>5;
    skip_finish_frame = 1;  /* 本测试按实际回包时序更新，不让简化桩额外制造编码器帧。 */
#ifdef REPLAY_SERVO
    if (shift >= 7) return 2;  /* 联合模式的最后一个参数改为超声波首发相位。 */
    servo_set_angle(SERVO_FRONT_DEG);  /* 实车由开机自检完成回正。 */
#else
    query_at = shift;
#endif
    pid_init(&g_car.pid); track_init(&g_car.track); avoid_init(&g_car.avoid);
    for (tick=0; tick<30000; tick++) {
        int front, mid;
        double dl, dr, ds;
        double alpha = h / (lag + h);  /* 简单一阶电机模型，lag=0 等同原回放的即时响应。 */
        speed_l += alpha * (wheel[0]*gain-speed_l);
        speed_r += alpha * (wheel[1]*gain-speed_r);
        dl = speed_l*h; dr = speed_r*h; ds=(dl+dr)/2;
        if (ds/h>max_speed) max_speed=ds/h;
        sample_encoders(dl,dr);
        if (avoiding) {
            obstacle_tick(ds,(dr-dl)/AVOID_TRACK_MM,&front,&mid);
            s = 3936+x;
            if (x>=1400) {
                if (g_car.avoid.completed!=1 || fabs(y)>25 || cos(angle)<0.95) break;
                avoiding=0; done=1;
            }
        } else {
            s += ds;
            front = line_at(s,&mid);
            if (!done && s>=3936) { avoiding=1; x=s-3936; }
        }
        if (!in && s>=6622) {short_x(28,7); in=1;}  /* 各给3 ms短脉冲，试验入口锁存。 */
        else if (!out && s>=7972) {short_x(7,28); out=1;}  /* 出口的左到右扫描。 */
        else run(front,mid,1);
        watch_commands(s);
        if (!started && (wheel[0] || wheel[1])) { started=1; start_at=g_control_ticks; }
        if (started) phase_ticks[g_car.avoid.state!=AVOID_NORMAL ? 9 : stage()]++;
        if (trace && (last_stage!=stage() || last_avoid!=g_car.avoid.state || tick%100==0 ||
                      (g_car.avoid.state && tick%10==0 && argc>6))) {
            printf("t=%5.2f s=%4.0f R%u S%d F%02d L%d R%d y=%.1f yaw=%.2f",tick*h,s,stage(),g_car.avoid.state,front,wheel[0],wheel[1],y,angle);
#ifdef PACE_ENABLE
            printf(" gain=%u q8=%u",g_car.pace.gain_milli,g_car.pace.scale_q8);
#endif
            if (g_car.avoid.state) {
                printf(" est=%.1f,%.2f side=%d flags=%u%u%u", g_car.avoid.lateral_mm, g_car.avoid.heading_rad,
                       g_car.avoid.sweep_cycle_min_cm, g_car.avoid.confirm_from_gap,
                       g_car.avoid.signed_feedback, g_car.avoid.stripe_state);
            }
            puts("");
        }
        last_stage=stage(); last_avoid=g_car.avoid.state;
        if (g_car.track.phase==END_STOPPED || g_car.avoid.state==AVOID_FAILED ||
            (status_title && !strcmp(status_title,"STOP")) || s>9400 || closest<85.0) break;
    }
    printf("gain=%.3f period=%d lag=%.3f phase=%d time=%.2f s=%.1f max=%.1f clearance=%.1f R%u S%d n=%d y=%.1f yaw=%.2f %s",
           gain,period,lag,shift,(g_control_ticks-start_at)*h,s,max_speed,closest-85,
           stage(),g_car.avoid.state,g_car.avoid.completed,y,angle,message ? message : "-");
    for(tick=0;tick<10;tick++) printf(" %.2f",phase_ticks[tick]*h);
    /* 从左到右依次为下环入口、下环出口、上方小圈入口和出口。 */
    printf(" steps=%d,%d,%d,%d",peak_steps[0],peak_steps[1],peak_steps[2],peak_steps[3]);
    puts("");
    if (g_car.track.state!=RUN_FINISH || !done || !in || !out || !phase_ticks[4] ||
        g_car.avoid.completed != 1 || closest < 85 ||
        !phase_ticks[6] || !phase_ticks[7] || s<9295 || s>9320 || wheel[0] || wheel[1]) return 1;
#ifdef PACE_ENABLE
    assert(displayed_ms == (g_control_ticks-start_at)*CONTROL_PERIOD_MS);
#endif
    return 0;
}
