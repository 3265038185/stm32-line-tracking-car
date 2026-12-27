/*
 * 主机端计时回放。复用正式 SysTick、路线控制器、AT8236 文字命令和停车逻辑。
 * 普通路段按轮程注入线形，不能据此证明轮胎在真实转弯中不会打滑。
 * 绕障区单独用差速运动学计算姿态，再从姿态求探头位图和超声回波。
 * 参数依次为轮速系数、普通编码器间隔(拍)、电机响应时间(秒)、回包起始相位。
 * 附加 curve 模式只测到障碍后弯道的出弯点再前进300 mm，不计入整圈时间。
 */
#define LAP_REPLAY
#include "track_replay.c"

/* 额外干扰只在 curve 几何回放时启用。一次漏报不会抹去真的编码器累计位移。 */
static int disturb;
static unsigned injected;
static unsigned lost_echo, hidden_front, missed_frame;   /* 分开记录三类输入污染是否真正到达控制器。 */
static double gain, lag, speed_l, speed_r, pulses_l, pulses_r;
static int period, shift, trace;
static unsigned start_at, query_at;
static double max_speed, closest = 1e6;
static unsigned phase_ticks[10];
static unsigned rolling_pauses; /* 发车以后、进入停车区以前，正常循迹时双轮同时为零的拍数。 */
static double x, y, angle;
static double bend, radius, half_width=6.0, max_error;
static int curve, direction, no_gain, gap_drop;

/* 每个探头到目标线的垂距。镜像右弯后可共用同一段直线、四分之一圆和出口直线。 */
static double error_at(double a, double b)
{
    if (!curve) return fabs(b);
    b*=direction;
    if (a<=bend && b<radius) return fabs(b);
    if (b>radius) return fabs(a-bend-radius);
    return fabs(hypot(a-bend,b-radius)-radius);
}

/* 障碍中心在 x=800 mm，远端 x=810 mm。记录车身和前排在交还循迹时的位置。
 * box_gap 是按长210、宽170 mm矩形车身计算的分离轴余量，单位 mm。 */
static double box_gap=1e6, inward_x, front_resume, center_resume, resume_y, resume_angle;
static int resumed, pivot_started;
static unsigned white_ticks, longest_white, white_run;  /* 回线已交接至下一弯前的前排空白。 */
static int zone_steps[5];  /* 普通循迹、避障确认、绕出、回线及断线接近、终点定位。 */

/* 只观察驱动板收到的轮令，不把这些数写回控制器。每段位置按 line_at 和
 * short_x 的赛道坐标固定，防止不同版本的阶段切换时刻不同而遗漏跳变。 */
static int peak_steps[4];
static void watch_commands(double s)
{
    static int previous[2];
    static const int bounds[4][2]={{805,1280},{2700,3400},{6500,6850},{7760,8100}};
    int i,side;
    /* 右转回线交接时观察实际串口帧。方向可以调整，但双轮平均值不能骤降。
     * 只检查正常前进且前排居中的交接拍，不限制故障或紧急制动。 */
    if (g_car.avoid.completed && g_car.avoid.state==AVOID_NORMAL &&
        g_control_ticks==g_car.avoid.handoff_tick && front_bits==4 &&
        previous[0]>0 && previous[1]>0 && wheel[0]>0 && wheel[1]>0)
        assert(previous[0]+previous[1]-wheel[0]-wheel[1]<=20);
    for (side=0; side<2; ++side) {
        int step=abs(wheel[side]-previous[side]);  /* 相邻两个10 ms控制拍的单侧指令差。 */
        for (i=0; i<4; ++i)
            if (s>=bounds[i][0] && s<bounds[i][1] && step>peak_steps[i])
                peak_steps[i]=step;
        /* 仅排除最终停轮，保留其他阶段的启动和等待，检查最坏情况。 */
        if (g_car.track.phase!=END_STOPPED) {
            int state=g_car.avoid.state;
            int zone=g_car.track.phase==END_DRIVE ? 4 : state==AVOID_NORMAL ? 0 :
                     state==AVOID_CONFIRM ? 1 : state>=AVOID_INWARD ? 3 : 2;
            if (step>zone_steps[zone]) zone_steps[zone]=step;
        }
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
    if ((disturb == 1 || disturb == 6) && g_car.avoid.state >= AVOID_LEFT && g_car.avoid.state <= AVOID_SEEK) {
        static unsigned requests;
        if (++requests % 13u == 0) {
            missed_frame++;
            injected++;
            return;
        }
    }
    s_encoder_total[AT8236_CH_FL] = s_encoder_total[AT8236_CH_RL] = (int32_t)pulses_l;
    s_encoder_total[AT8236_CH_FR] = s_encoder_total[AT8236_CH_RR] = (int32_t)pulses_r;
    total_frame++;  /* 只在新回包到来时推进帧序号。 */
}

/* 障碍近端固定在 x=790。厚度沿 x 方向，左侧边界为 y=edge。 */
/* 实车障碍沿行驶方向长 30 mm，正面宽 50 mm。默认按黑线居中放置。 */
static double depth = 30, edge = 25, right_edge = -25, sensor_bias, sonar_angle;
static int echo_at(double ray)
{
    int cm;
    ray += sonar_angle;
    for (cm = 2; cm <= 100; cm++) {
        double px = x + 5*cos(angle) + cm*10*cos(ray);
        double py = y + 5*sin(angle) + cm*10*sin(ray);
        if (px >= 790 && px <= 790 + depth && py >= right_edge && py <= edge) return (int)fmax(2, cm + sensor_bias);
    }
    return 0;  /* 无回波与没有新测量(-1)分开。 */
}

static void obstacle_tick(double ds, double da, int *front, int *mid)
{
    int j;
    double dx, dy;
    x += ds * cos(angle + da/2); y += ds * sin(angle + da/2);
    angle += da;
    dx = fmax(0, fabs(x-790-depth/2)-depth/2); dy = fmax(0, fmax(y-edge,right_edge-y));
    if (hypot(dx,dy) < closest) closest = hypot(dx,dy);
    {
        /* 同时投影到赛道的两轴和车身的两轴，避免圆形近似漏掉转弯时的车角。 */
        double w = depth*0.5, v = (edge-right_edge)*0.5;
        double cx=x-790.0-w, cy=y-right_edge-v, c=cos(angle), t=sin(angle);
        double gap=fmax(fabs(cx)-w-105*fabs(c)-85*fabs(t),
                        fabs(cy)-v-105*fabs(t)-85*fabs(c));
        gap=fmax(gap,fabs(cx*c+cy*t)-105-w*fabs(c)-v*fabs(t));
        gap=fmax(gap,fabs(-cx*t+cy*c)-85-w*fabs(t)-v*fabs(c));
        if (gap<box_gap) box_gap=gap;
    }
    if (curve && x>bend-SENSOR_ROW_GAP_MM) {
        /* 到达弯道时起，记录底盘中心和弯道的最大偏差。 */
        double error=error_at(x,y);
        if (error>max_error) max_error=error;
    }
    /* 保留前排和中排的真实相对位置。不能在回线后直接把车头和航向重置为0。 */
    *front = *mid = 0;
    for (j=0; j<5; j++)
        if (error_at(x+SENSOR_ROW_GAP_MM*cos(angle)-(2-j)*15*sin(angle),
                     y+SENSOR_ROW_GAP_MM*sin(angle)+(2-j)*15*cos(angle)) <= half_width) *front |= 1<<j;
    for (j=0; j<4; j++)
        if (error_at(x-(1.5-j)*15*sin(angle),y+(1.5-j)*15*cos(angle)) <= half_width) *mid |= 1<<j;
#ifdef REPLAY_SERVO
    {
        /* 按发射时探头朝向生成回波，近距离下一拍完成，超时按40 ms计。
         * 必须等上一次收到或超时，才能把零距离交给真实的舵机判据。 */
        static unsigned ready_at;
        static int pending_cm;
        if (ready_at && g_control_ticks == ready_at) {
            next_echo = (int16_t)pending_cm;
            ready_at = 0;
            /* 分别注入漏回波、远反射和未完成的样本。组合测试同时丢帧和遮挡。
             * 三种干扰都在 S5 中注入，控制器只能读到干扰后的信号。 */
            if (!lost_echo && g_car.avoid.state == AVOID_BYPASS &&
                servo_get_angle() <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG &&
                g_control_ticks - g_car.avoid.entered >= 24) {
                if (disturb == 2 && next_echo > 0) { next_echo = 0; lost_echo++; injected++; }
                if (disturb == 3 && servo_get_angle() > SERVO_SWEEP_LOW_DEG) {
                    next_echo = 39; lost_echo++; injected++;
                }
                if (disturb == 4 || disturb == 6) { next_echo = -1; lost_echo++; injected++; }
            }
            if (next_echo >= 0) measured_cm = (uint16_t)next_echo;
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
    double center_mm = 0.0; /* 由模拟车轮位移独立积分，不用固件的里程数反推。 */
    double bias=0, offset=0;  /* 左右轮响应偏差与进入绕障直道时的车身横向偏移。 */
    unsigned tick;
    int in=0, out=0, avoiding=0, done=0, started=0;
    unsigned last_stage=0, last_avoid=0;
    unsigned stripe_tick=0, handoff_ticks=0, handoff_stops=0, low_ticks=0;
    double bypass_start=0.0, bypass_mm=0.0;
    trace = argc > 1 && !strcmp(argv[argc-1], "trace");
    if (trace) argc--;
    gain = argc>1 ? atof(argv[1]) : 0.34;
    period = argc>2 ? atoi(argv[2]) : 10;
    lag = argc>3 ? atof(argv[3]) : 0;
    shift = argc>4 ? atoi(argv[4]) : 0;
    if (gain <= 0 || lag < 0 || period <= 0 || shift < 0) return 2;  /* 不允许无效测试参数。 */
    curve = argc>5 && !strcmp(argv[5],"curve");
    if (curve) {
        if (argc != 12 && argc != 14 && argc != 18 && argc != 19) return 2;
        /* 依次为障碍物厚度、左侧边缘、回波偏差和舵机指向误差。 */
        if (argc >= 18) {
            right_edge = -150.0;  /* 显式指定障碍尺寸的旧压力用例保留原有右边界。 */
            depth = atof(argv[14]); edge = atof(argv[15]); sensor_bias = atof(argv[16]);
            sonar_angle = atof(argv[17]) * 3.14159265 / 180.0;
            if (depth <= 0 || edge <= 0 || fabs(sensor_bias) > 50) return 2;
        }
        if (argc == 19) {
            disturb = atoi(argv[18]);
            if (disturb < 0 || disturb > 6) return 2;
        }
        bend = 790 + depth + atof(argv[6]);  /* 弯道距离从障碍物后表面起量。 */
        direction=atoi(argv[7]);  /* 左转取1，右转取-1。 */
        radius=atof(argv[8]);
        half_width=atof(argv[9]);
        no_gain=atoi(argv[10]);  /* 只在主机压力测试中清零标定值。 */
        gap_drop=atoi(argv[11]); /* 每隔多少拍人为漏读一拍前排，0表示不漏。 */
        if (argc>=14) {
            bias=atof(argv[12]);    /* +0.04表示左侧慢4%、右侧快4%。 */
            offset=atof(argv[13]);  /* 横向起始位置，正值在黑线左侧，单位mm。 */
            if (fabs(bias)>=1.0) return 2;
        }
        if (bend <= 790 + depth || (direction!=1 && direction!=-1) || radius<=0 ||
            half_width<=0 || gap_drop<0) return 2;
    }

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
        speed_l += alpha * (wheel[0]*gain*(1-bias)-speed_l);
        speed_r += alpha * (wheel[1]*gain*(1+bias)-speed_r);
        dl = speed_l*h; dr = speed_r*h; ds=(dl+dr)/2;
        if (ds/h>max_speed) max_speed=ds/h;
        center_mm += fabs(ds); /* 转弯、绕障和终点前的最后一段都属于本趟。 */
        sample_encoders(dl,dr);
        if (avoiding) {
            obstacle_tick(ds,(dr-dl)/AVOID_TRACK_MM,&front,&mid);
            s = 3936+x;
            if (curve) {
                if (direction*y>=radius+300.0 && x>bend-100) { done=1; break; }
                if (x>bend+radius+200 || max_error>150.0 || (x>bend && direction*y< -80)) break;
                if (gap_drop && tick%(unsigned)gap_drop==0) front=0;
            /* 回线校验中故意漏掉至多五拍前排读数。 */
            if ((disturb == 5 || disturb == 6) && g_car.avoid.state == AVOID_BACK &&
                g_car.avoid.verifying && hidden_front < 5) {
                front = 0;
                hidden_front++;
                injected++;
            }
            } else if (x>=1400) {
                if (g_car.avoid.completed!=1 || fabs(y)>25 || cos(angle)<0.95) break;
                avoiding=0; done=1;
            }
        } else {
            s += ds;
            front = line_at(s,&mid);
            if (!done && s>=3936) { avoiding=1; x=s-3936; y=offset; }
        }
        if (!in && s>=6622) {short_x(28,7); in=1;}  /* 各给3 ms短脉冲，试验入口锁存。 */
        else if (!out && s>=7972) {short_x(7,28); out=1;}  /* 出口的左到右扫描。 */
        else run(front,mid,1);
        if (no_gain) {
            /* 模拟始终没有足够直线完成标定。保留编码器脉冲，不能把它当作拔掉编码器。 */
            g_car.pace.gain_milli=0;
            g_car.pace.forward_l=g_car.pace.forward_r=0;
            g_car.pace.learning=0;
        }
        if (resumed && avoiding && x + SENSOR_ROW_GAP_MM*cos(angle) < (curve ? bend : 1410.0)) {
            /* 不统计绕障离开黑线的过程，也不把下一弯的侧向信号算进来。 */
            if (!front) {
                white_ticks++;
                if (++white_run > longest_white) longest_white=white_run;
            } else white_run=0;
        }
        watch_commands(s);
        /* 用串口实际发出的两侧轮令统计接线过程，不把原地转向误记为停车。 */
        if (g_car.avoid.state==AVOID_BYPASS && last_avoid!=AVOID_BYPASS) bypass_start=x;
        if (g_car.avoid.state==AVOID_BACK && g_car.avoid.stripe_state && !stripe_tick)
            stripe_tick=tick;
        if (stripe_tick && !resumed) {
            if (!wheel[0] && !wheel[1]) handoff_stops++;
            if (wheel[0]+wheel[1]<200) low_ticks++;
        }
        if (!pivot_started && g_car.avoid.state==AVOID_INWARD) {
            bypass_mm=x-bypass_start; inward_x=x; pivot_started=1;  /* 记下开始右转的位置。 */
        }
        if (!resumed && g_car.avoid.completed && g_car.avoid.state==AVOID_NORMAL) {
            if (stripe_tick) handoff_ticks=tick-stripe_tick;
            resumed=1; center_resume=x-790.0-depth;
            front_resume=center_resume+SENSOR_ROW_GAP_MM*cos(angle);
            resume_y=y; resume_angle=angle;
        }
        if (!started && (wheel[0] || wheel[1])) { started=1; start_at=g_control_ticks; }
        if (started && g_car.avoid.state==AVOID_NORMAL && g_car.track.phase==END_WAIT &&
            !wheel[0] && !wheel[1]) rolling_pauses++;
        if (started) phase_ticks[g_car.avoid.state!=AVOID_NORMAL ? 9 : stage()]++;
        if (trace && (last_stage!=stage() || last_avoid!=g_car.avoid.state || tick%100==0 ||
                      (g_car.avoid.state && tick%10==0 && argc>6))) {
            printf("t=%5.2f s=%4.0f R%u S%d F%02d L%d R%d y=%.1f yaw=%.2f",tick*h,s,stage(),g_car.avoid.state,front,wheel[0],wheel[1],y,angle);
            printf(" gain=%u q8=%u",g_car.pace.gain_milli,g_car.pace.scale_q8);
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
    printf("s5_mm=%.1f handoff_ms=%u low_ms=%u stop_ms=%u ",bypass_mm,
           handoff_ticks*CONTROL_PERIOD_MS,low_ticks*CONTROL_PERIOD_MS,handoff_stops*CONTROL_PERIOD_MS);
    if (disturb) printf("inj=%u ", injected);
    if (disturb == 6) printf("lost=%u/%u/%u ", missed_frame, lost_echo, hidden_front);
    printf("pauses=%u white=%u span=%u ",rolling_pauses,white_ticks*CONTROL_PERIOD_MS,longest_white*CONTROL_PERIOD_MS);
    if (curve) {
        printf("x=%.1f S%d F%u Y%.1f H%.3f ",x,g_car.avoid.failed_stage,g_car.sensor.raw,
               g_car.avoid.lateral_mm,g_car.avoid.heading_rad);
        printf("done=%d phase=%d resume=%d pos=%.1f cy=%.1f theta=%.3f dx=%.1f y=%.1f align=%.3f err=%.1f box=%.1f time=%.2f %s\n",
               done,g_car.avoid.state,resumed,front_resume,resume_y,resume_angle,x-bend-radius,
               y,direction*sin(angle),max_error,box_gap,(g_control_ticks-start_at)*h,message?message:"-");
        /* 回线必须赶在前排压到弯道前。出弯300 mm后再验证位置和朝向。 */
        if (disturb == 6 && (!missed_frame || !lost_echo || !hidden_front)) return 1;
        return !done || rolling_pauses || !pivot_started || !resumed || front_resume>=bend-790.0-depth || box_gap<=0 ||
               fabs(x-bend-radius)>25 || direction*sin(angle)<.95 || max_error>75;
    }
    printf("gain=%.3f period=%d lag=%.3f phase=%d time=%.2f s=%.1f max=%.1f clearance=%.1f R%u S%d n=%d y=%.1f yaw=%.2f %s",
           gain,period,lag,shift,(g_control_ticks-start_at)*h,s,max_speed,closest-85,
           stage(),g_car.avoid.state,g_car.avoid.completed,y,angle,message ? message : "-");
    for(tick=0;tick<10;tick++) printf(" %.2f",phase_ticks[tick]*h);
    /* front 以障碍物远端为零，return 为从开始右转到交接的纵向投影。 */
    printf(" box=%.1f front=%.1f return=%.1f y0=%.1f yaw0=%.3f peaks=%d,%d,%d,%d,%d",
        box_gap,front_resume,center_resume+790.0+depth-inward_x,resume_y,resume_angle,
        zone_steps[0],zone_steps[1],zone_steps[2],zone_steps[3],zone_steps[4]);
    printf(" trip_mm=%u model_mm=%.2f", (unsigned)displayed_mm, center_mm);
    /* 从左到右依次为下环入口、下环出口、上方小圈入口和出口。 */
    printf(" steps=%d,%d,%d,%d",peak_steps[0],peak_steps[1],peak_steps[2],peak_steps[3]);
    puts("");
    if (g_car.track.state!=RUN_FINISH || !done || !in || !out || !phase_ticks[4] ||
        g_car.avoid.completed != 1 || closest < 85 || !resumed || !pivot_started ||
        /* 编码器按帧采样，换向时有量化误差。正常全程允许的误差为 1%。 */
        !displayed_mm || fabs((double)displayed_mm - center_mm) > center_mm * 0.01 ||
        /* 在这组正常全程工况，普通循迹不能停轮或在一拍内跳变超过单轮量程的10%。 */
        rolling_pauses || zone_steps[0]>DRIVER_COMMAND_LIMIT/10 ||
        box_gap<=0 || front_resume>=600.0 ||
        !phase_ticks[6] || !phase_ticks[7] || s<9295 || s>9320 || wheel[0] || wheel[1]) return 1;
    assert(displayed_ms == (g_control_ticks-start_at)*CONTROL_PERIOD_MS);
    return 0;
}
