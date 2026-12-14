/* 桌面回归：模拟GPIO读数和串口输出。控制周期、位图滤波、PID、路线
 * 状态机均来自固件。每个用例单独启动进程，等价于一次上电。 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#define main firmware_main
#include "../User/main.c"
#undef main
#define __DMB() ((void)0) /* 桌面回放单线程，按字节模拟中断输入 */
#define CAR_HOST_REPLAY 1
#include "../User/at8236.c"
#include "../User/bluetooth.c"

static uint8_t front_bits, middle_bits;
static int16_t wheel[4];
static const char *message;
static char serial_output[256];
static unsigned serial_size;
static uint8_t capture_serial;
static uint16_t measured_cm;
uint16_t ultrasonic_get_distance_cm(void) { return measured_cm; }

uint16_t GPIO_ReadInputData(GPIO_TypeDef *port)
{
    return port == GPIOA ? front_bits : ((middle_bits ^ 15u) << 12);
}
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pins) { (void)port; (void)pins; }
static int16_t next_echo = -1;
int16_t ultrasonic_poll(uint32_t tick)
{
    int16_t result = next_echo;
    (void)tick;
    next_echo = -1;
    return result;
}
FlagStatus USART_GetFlagStatus(USART_TypeDef *port, uint16_t flag)
{
    assert((port == USART1 || port == USART3) && flag == USART_FLAG_TXE);
    return SET;
}
void USART_SendData(USART_TypeDef *port, uint16_t data)
{
    static char frame[64];
    static size_t length;
    double channel[4];
    int i;
    if (port == USART3) {
        if (capture_serial) {
            assert(serial_size + 1u < sizeof serial_output);
            serial_output[serial_size++] = (char)data;
            serial_output[serial_size] = 0;
        }
        return;
    }
    assert(port == USART1 && length < sizeof(frame)-1);
    frame[length++] = (char)data;
    if (data != '!') return;
    frame[length] = 0;
    assert(sscanf(frame,"$Car:%lf,%lf,%lf,%lf!",channel,channel+1,channel+2,channel+3)==4);
    for (i=0; i<4; ++i) {
        double speed = -1000.0 * channel[3-i]; /* D,C,B,A = FL,FR,RL,RR */
        wheel[i] = (int16_t)(speed + (speed >= 0 ? 0.5 : -0.5));
        assert(abs_i16(wheel[i]) <= TRACK_SPEED_LIMIT);
    }
    length = 0;
}
static const char *ring_label;
void oled_show_ring(const char *label) { ring_label=label; }
void oled_show_tuning(int16_t e,int16_t l,int16_t r) { (void)e; (void)l; (void)r; }
static const char *status_title;
void oled_show_status(const char *a,const char *b) { status_title=a; message = b; }
void oled_show_avoid_fault(const char *reason, uint32_t stage, uint32_t q,
    uint32_t f, uint32_t b, uint32_t e, int16_t l, int16_t r)
{
    (void)stage; (void)q; (void)f; (void)b; (void)e; (void)l; (void)r;
    message = reason;
}


static int skip_finish_frame;
static void run(int front, int middle, unsigned ticks)
{
    front_bits = (uint8_t)front;
    middle_bits = (uint8_t)middle;
    while (ticks--) {
        for (unsigned ms=0; ms<CONTROL_PERIOD_MS; ms++) SysTick_Handler();
        if (finish_approach && !skip_finish_frame) total_frame++;
        control_step();
        while (!bluetooth_tx_empty()) tx_ready();
        assert(wheel[0] == wheel[2] && wheel[1] == wheel[3]); /* 普通轮同侧同速 */
        assert(wheel[0] >= -TRACK_SPEED_LIMIT && wheel[0] <= TRACK_SPEED_LIMIT);
        assert(wheel[1] >= -TRACK_SPEED_LIMIT && wheel[1] <= TRACK_SPEED_LIMIT);
    }
}

/* 控制拍开始和结束都只有中央见黑，交点仅存在于中间的毫秒采样。 */
static void short_x(unsigned first, unsigned second)
{
    for (unsigned ms=0;ms<10;ms++) {
        front_bits = ms>=1 && ms<=3 ? first : ms>=5 && ms<=7 ? second : 4;
        SysTick_Handler();
    }
    control_step();
}

static unsigned stage(void)
{
    return trace_rows[(trace_write + TRACE_ROWS - 1u) % TRACE_ROWS].middle_route >> 4;
}

/* 平面差速回放：12mm宽直线，障碍左缘距线100mm；未实测的右缘沿用150mm。按车身位姿
 * 计算探头是否压线、声束与方块的交点，固件只接收GPIO、回波和编码器。 */
static unsigned obstacle_target = 3, encoder_period = 2;
static void obstacle_course(int gap, int no_exit, int extra_lines)
{
    double x = 0, y = 0, yaw = 0, pulses_l = 0, pulses_r = 0;
    double follow_until = 0;
    int tick, j, crossed_gap = 0;
    for (tick = 0; tick < 20000 && (g_car.avoid.completed < obstacle_target || x < follow_until); tick++) {
        double dl = wheel[0] * 0.009, dr = wheel[1] * 0.009;
        double ds = (dl + dr) / 2, angle = (dr - dl) / AVOID_TRACK_MM;
        int front = 0, mid = 0;
        unsigned completed = g_car.avoid.completed;
        x += ds * cos(yaw + angle/2);
        y += ds * sin(yaw + angle/2);
        yaw += angle;
        pulses_l += dl * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        pulses_r += dr * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        if (tick % (g_car.avoid.state == AVOID_NORMAL ? 10 : encoder_period) == 0) {
            s_encoder_total[AT8236_CH_FL] = (int32_t)pulses_l;
            s_encoder_total[AT8236_CH_FR] = (int32_t)pulses_r;
            s_encoder_total[AT8236_CH_RL] = (int32_t)pulses_l;
            s_encoder_total[AT8236_CH_RR] = (int32_t)pulses_r;
            total_frame++;
        }
        for (j=0; j<5; j++)
            if (fabs(y + SENSOR_ROW_GAP_MM*sin(yaw) + (2-j)*15*cos(yaw)) <= 6) front |= 1<<j;
        for (j=0; j<4; j++)
            if (fabs(y + (1.5-j)*15*cos(yaw)) <= 6) mid |= 1<<j;
        if (gap && x + SENSOR_ROW_GAP_MM*cos(yaw) >= 215 &&
            (no_exit || x + SENSOR_ROW_GAP_MM*cos(yaw) < 985)) front = 0;
        if (gap && x >= 215 && (no_exit || x < 985)) mid = 0;
        if (extra_lines) {
            /* 原线左方55mm铺平行线；回到预计出口附近另放20mm长的短线。
             * 按每只探头的世界坐标读数，横穿和顺行时投影不同。 */
            for (j=0; j<9; ++j) {
                double ahead = j < 5 ? SENSOR_ROW_GAP_MM : 0;
                double offset = j < 5 ? (2-j)*15 : (1.5-(j-5))*15;
                double px = x + ahead*cos(yaw) - offset*sin(yaw);
                double py = y + ahead*sin(yaw) + offset*cos(yaw);
                double parallel_y = extra_lines == 2 ? 30 : 55;
                if ((px > 450 && fabs(py-parallel_y) <= 6) ||
                    (extra_lines == 2 && fabs(px - py - 1040) <= 7) ||
                    (px >= 1040 && px <= 1060 && fabs(py) <= 6)) {
                    if (j < 5) front |= 1<<j;
                    else mid |= 1<<(j-5);
                }
            }
        }
        if (tick % 7 == 0) {
            int cm;
            next_echo = 0;
            for (cm=2; cm<=100 && !next_echo; cm++) {
                double sx = x + (5 + cm*10)*cos(yaw), sy = y + (5 + cm*10)*sin(yaw);
                for (j=0; j<(int)obstacle_target; j++)
                    if (fabs(sx - (650 + 1100*j)) <= 10 && sy >= -150 && sy <= 100) next_echo = cm;
            }
        }
        for (j=0; j<(int)obstacle_target; j++) {
            /* 底盘用半径85mm圆近似；与方块之间应有足够空间。 */
            double dx = fmax(0, fabs(x-(650 + 1100*j))-10), dy = fmax(0, fmax(y-100,-150-y));
            if (dx*dx + dy*dy <= 85*85) fprintf(stderr,"collision x=%.1f y=%.1f yaw=%.2f state=%u\n",x,y,yaw,g_car.avoid.state);
            assert(dx*dx + dy*dy > 85*85);
        }
        /* 舵机桩不产生扫程。用右侧声束与场景求交生成旁通输入；
         * 100cm表示远处背景的有效反射，无回波由独立用例覆盖。 */
        if ((g_car.avoid.state==AVOID_PARALLEL || g_car.avoid.state==AVOID_BYPASS) && tick%40==0) {
            int cm,deg,nearest=100;
            for (deg=SERVO_SWEEP_LOW_DEG;deg<=SERVO_SWEEP_LOW_DEG+SERVO_SWEEP_STEP_DEG;deg+=10) {
                double ray=yaw+(deg-(int)SERVO_FRONT_DEG)*3.14159265/180;
                for (cm=2;cm<nearest;cm++) {
                    double sx=x+5*cos(yaw)+cm*10*cos(ray),sy=y+5*sin(yaw)+cm*10*sin(ray);
                    for (j=0;j<(int)obstacle_target;j++)
                        if (fabs(sx-(650+1100*j))<=10 && sy>=-150 && sy<=100) nearest=cm;
                }
            }
            g_car.avoid.sweep_cycle_min_cm=nearest;
            g_car.avoid.sweep_cycle_done=1;
        }
        {
            int l=wheel[0], r=wheel[1];
            avoid_state_t prior=g_car.avoid.state;
            run(front, mid, 1);
            if (prior==AVOID_BACK && g_car.avoid.state==AVOID_BACK && !gap && !extra_lines &&
                (l || r) && (wheel[0] || wheel[1]) && !g_car.avoid.return_near &&
                g_car.avoid.stripe_state && !g_car.avoid.limit_check && !g_car.avoid.confirm_from_gap) {
                assert(abs_i16(wheel[0]-l)<=16 && abs_i16(wheel[1]-r)<=16);
            }
        }
        if (completed != g_car.avoid.completed) {
            assert(!no_exit && fabs(y) < 25 && cos(yaw) > 0.95);
            assert(wheel[0]>0 && wheel[1]>0);
            if (obstacle_target==1) follow_until=x+300;
        }
        if (follow_until) {
            if (g_car.avoid.state!=AVOID_NORMAL || fabs(y)>=25)
                fprintf(stderr,"after handoff tick=%d x=%.1f y=%.1f yaw=%.2f state=%u\n",tick,x,y,yaw,g_car.avoid.state);
            assert(g_car.avoid.state==AVOID_NORMAL && fabs(y)<25);
        }
        if (g_car.avoid.state == AVOID_GAP_APPROACH) crossed_gap = 1;
        if (no_exit && g_car.avoid.state == AVOID_FAILED) {
            assert(crossed_gap && x > 900 && !wheel[0] && !wheel[1] && !g_car.avoid.completed);
            assert(g_car.avoid.failed_stage == AVOID_SEEK);
            assert(!strcmp(message,"NO LINE") || (extra_lines && !strcmp(message,"ALIGN LOST")));
            return;
        }
        if (message) fprintf(stderr, "tick=%d x=%.1f y=%.1f yaw=%.2f state=%u %s\n",
                             tick,x,y,yaw,g_car.avoid.state,message);
        assert(!message && stage() == 0);
    }
    printf("completed=%u x=%.0f y=%.0f yaw=%.2f gap_approach=%d\n", g_car.avoid.completed,x,y,yaw,crossed_gap);
    assert(x>=follow_until);
    assert(!no_exit && (!gap || crossed_gap) && g_car.avoid.completed == obstacle_target && fabs(y) < 25 && cos(yaw) > 0.9);
}

/* Inject real wheel travel, independent of the number of sensor samples. */
static void advance_mm(unsigned mm)
{
    s_encoder_total[AT8236_CH_FL] += mm * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q + 1u;
    total_frame++;
}

static void check_finish_distance(void)
{
    unsigned pulses = (FINISH_RUN_MM-1u) * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
    assert(wheel[0]==BASE_SPEED_ALIGN && wheel[1]==wheel[0]);
    s_encoder_total[AT8236_CH_FL]+=pulses;
    s_encoder_total[AT8236_CH_FR]+=pulses;
    total_frame++; run(0,0,1);
    assert(wheel[0]==BASE_SPEED_ALIGN && wheel[1]==wheel[0]);
    pulses = FINISH_RUN_MM * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q + 1u - pulses;
    s_encoder_total[AT8236_CH_FL]+=pulses;
    s_encoder_total[AT8236_CH_FR]+=pulses;
    total_frame++; run(0,0,1);
    assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);
}

int main(int argc, char **argv)
{
    int inner, before, i;
    assert(argc == 2);
    pid_init(&g_car.pid);
    track_init(&g_car.track);
    avoid_init(&g_car.avoid);
    run(4, 6, 120);
    if (!strcmp(argv[1],"global-black")) {
        run(31,0,350);
        assert(g_car.track.phase==END_WAIT && g_car.track.state!=RUN_FINISH);
        assert(wheel[0]>0 && wheel[1]>0);
        return 0;
    }
    if (!strcmp(argv[1],"sensor-jump")) {
        sensor_t front={0};
        mid_valid=0;
        sensor_select(&front,16); assert(front.error==0);
        sensor_select(&front,1); assert(front.error==0);
        sensor_select(&front,1); assert(front.error==0);
        sensor_select(&front,1); assert(front.error==-200);
        sensor_select(&front,16); sensor_select(&front,0);
        assert(front.lost && front.error==-200);
        sensor_select(&front,16); sensor_select(&front,16);
        assert(front.error==-200);
        sensor_select(&front,16); assert(front.error==200);
        return 0;
    }
    if (!strcmp(argv[1],"road-curve")) {
        for (i=0;i<2;i++) {
            int sign=i?-1:1;
            run(i?16:1,6,30);
            run(i?8:2,6,35);
            assert(sign*(wheel[1]-wheel[0])>=270 && wheel[0]>0 && wheel[1]>0);
            run(i?12:6,6,18);
            assert(sign*(wheel[1]-wheel[0])>=180);
            run(4,6,6);
            assert(sign*(wheel[1]-wheel[0])>40);
            run(i?8:2,6,10);
            assert(sign*(wheel[1]-wheel[0])>100);
            run(4,6,80);
            assert(wheel[0]==wheel[1] && wheel[0]>0);
        }
        return 0;
    }
    if (!strcmp(argv[1], "timed-turn")) {
        assert(line_turn_ramp(2,1000)==0);
        for (i=1;i<=50;i++)
            assert(line_turn_ramp(1,1000+i)==(i<40 ? i : 40));
        assert(line_turn_ramp(6,1051)==0); /* 左二仍亮，但中央也亮了。 */
        assert(line_turn_ramp(8,1052)==0 && line_turn_ramp(16,1053)==-1);
        assert(line_turn_ramp(2,1054)==0 && line_turn_ramp(2,1055)==1);
        assert(line_turn_ramp(2,1070)==0); /* 避障接管等造成的节拍间隔 */
    } else if (!strcmp(argv[1], "rolling-trim")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;
        a.heading_rad=-(a.leg_angle+AVOID_RETURN_EXTRA_RAD);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            (AVOID_BACK_TRIM_MM+5u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        ++total_frame; sensor_select(&s,16);
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && l>r && r>0);
        /* At the former 4-degree trim, another 15 degrees remain. */
        a.heading_rad-=0.069813f;
        assert(fabsf(AVOID_BACK_TRIM_RAD-0.069813f-0.261799f)<0.00001f);
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && l>r && r>0);
        a.heading_rad-=0.261799f+0.01f;
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && l==r && r>0);
        assert(avoid_step(&a,103,3,1,&s,&l,&r) && !l && !r && a.state==AVOID_FAILED);
    } else if (!strcmp(argv[1], "return-extra") || !strcmp(argv[1], "return-unseen")) {
        avoid_t a; sensor_t s={0};int16_t l,r;unsigned t;
        avoid_init(&a);a.state=AVOID_BACK;
        a.progressed=a.encoder_tick=100;a.encoder_frame=total_frame;
        a.confirm_from_gap = !strcmp(argv[1], "return-extra");
        mid_mask=mid_valid=0;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            (AVOID_SIDE_MM+1u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        ++total_frame;
        for(t=100;t<170;t++) {
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));
            assert(a.state==AVOID_BACK && l==AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT && r==l);
        }
        assert(avoid_step(&a,170,-1,1,&s,&l,&r));
        if (a.confirm_from_gap) assert(a.state==AVOID_ALIGN && l==0 && r==0);
        else assert(a.state==AVOID_BACK && l>0 && r>0);
    } else if (!strcmp(argv[1], "curve-rejoin") || !strcmp(argv[1], "front-only-curve")) {
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned tick;
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;
        a.heading_rad=-0.65f; a.sign_l=a.sign_r=1;
        sensor_select(&s,4); mid_valid=strcmp(argv[1],"front-only-curve")!=0; mid_mask=mid_valid?6:0;
        for (tick=100;tick<155;tick++) {
            ++total_frame;
            s_encoder_total[AT8236_CH_FL]+=13;
            s_encoder_total[AT8236_CH_FR]+=13;
            if (!avoid_step(&a,tick,-1,1,&s,&l,&r)) break;
            assert(a.state==AVOID_BACK && l>0 && r>0);
        }
        assert(tick>101 && a.state==AVOID_NORMAL && a.completed && a.heading_rad < -0.5f);
    } else if (!strcmp(argv[1], "limit-line") || !strcmp(argv[1], "limit-right")) {
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned t;
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;
        a.lateral_mm=150; mid_mask=mid_valid=0;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            (AVOID_SIDE_MM+131u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        ++total_frame; sensor_select(&s,16);
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.limit_check && l>0 && r>0);
        for(t=101;t<150;t++) {
            ++total_frame;
            assert(avoid_step(&a,t,-1,1,&s,&l,&r) && l>0 && r>0);
        }
        if (!strcmp(argv[1],"limit-line")) {
            sensor_select(&s,4);
            for(t=150;t<152;t++) assert(avoid_step(&a,t,-1,1,&s,&l,&r) && l>0 && r>0);
            assert(!avoid_step(&a,152,-1,1,&s,&l,&r) && a.state==AVOID_NORMAL);
        } else {
            for(t=150;t<200;t++) {
                ++total_frame;
                s_encoder_total[AT8236_CH_FL]+=3;
                s_encoder_total[AT8236_CH_FR]+=3;
                assert(avoid_step(&a,t,-1,1,&s,&l,&r) && l>0 && r>0);
            }
            for(;t<400 && a.state==AVOID_BACK;t++) {
                ++total_frame;
                s_encoder_total[AT8236_CH_FL]+=12;
                s_encoder_total[AT8236_CH_FR]+=12;
                assert(avoid_step(&a,t,-1,1,&s,&l,&r));
                if (!l && !r) break;
            }
            assert(!l && !r);
            for(;t<500 && a.state==AVOID_BACK;t++) {
                ++total_frame;
                assert(avoid_step(&a,t,-1,1,&s,&l,&r) && !l && !r);
            }
            assert(a.state==AVOID_FAILED && !strcmp(a.failure,"NO LINE"));
        }
    } else if (!strcmp(argv[1], "back-no-enc")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_frame=total_frame;
        a.encoder_tick=100; mid_valid=0; mid_mask=0;
        a.pose_l=s_encoder_total[AT8236_CH_FL]; a.pose_r=s_encoder_total[AT8236_CH_FR];
        sensor_select(&s,16);
        assert(avoid_step(&a,180,-1,1,&s,&l,&r) && !l && !r && !a.stripe_state);
        { avoid_t timeout=a;
          assert(avoid_step(&timeout,260,-1,1,&s,&l,&r) && !strcmp(timeout.failure,"NO ENC")); }
        { unsigned tick; avoid_t center=a;
          sensor_select(&s,4);
          for(tick=181;tick<184;tick++)
              assert(avoid_step(&center,tick,-1,1,&s,&l,&r) && l>0 && r>0);
          sensor_select(&s,31);
          assert(avoid_step(&center,188,-1,1,&s,&l,&r) && !l && !r);
          sensor_select(&s,4);
          for(tick=189;tick<192;tick++)
              assert(avoid_step(&center,tick,-1,1,&s,&l,&r) && center.state==AVOID_BACK);
          assert(!avoid_step(&center,192,-1,1,&s,&l,&r) && center.state==AVOID_NORMAL);
        }
        sensor_select(&s,2);
        assert(avoid_step(&a,181,-1,1,&s,&l,&r) && a.stripe_state && l>0 && r>0);
        sensor_select(&s,4); mid_valid=1; mid_mask=6;
        assert(avoid_step(&a,182,-1,1,&s,&l,&r));
        assert(avoid_step(&a,183,-1,1,&s,&l,&r));
        assert(avoid_step(&a,184,-1,1,&s,&l,&r));
        assert(!avoid_step(&a,185,-1,1,&s,&l,&r) && a.state==AVOID_NORMAL);
    } else if (!strcmp(argv[1], "return-crossing")) {
        avoid_t a; sensor_t s={0};int16_t l,r;unsigned t;
        avoid_init(&a);a.state=AVOID_BACK;
        a.progressed=a.encoder_tick=100;a.encoder_frame=total_frame;
        a.lateral_mm=280; a.heading_rad=-1.5707963f;a.sign_l=a.sign_r=1;mid_mask=mid_valid=0;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            145u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        ++total_frame;
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.state==AVOID_BACK);
        /* Near the estimated lane, the right outer/inner pair can appear first. */
        {
            avoid_t trial=a;
            unsigned right_masks[]={16u,24u,8u};
            trial.lateral_mm=0; trial.heading_rad=0;
            for(t=0;t<3;t++) {
                /* A transient previous candidate must not survive right-only contact. */
                trial.stripe_state=1;
                trial.verifying=1;
                sensor_select(&s,(uint8_t)right_masks[t]);
                assert(avoid_step(&trial,101+t,-1,1,&s,&l,&r));
                assert(!trial.stripe_state && trial.state==AVOID_BACK && l==r && l>0);
            }
        }
        for (t=1;t<=31;t++) {
            avoid_t trial=a;
            sensor_select(&s,16u);
            assert(avoid_step(&trial,100,-1,1,&s,&l,&r) && !trial.stripe_state && l==r && l>0);
            sensor_select(&s,(uint8_t)t);
            if (!(t & 3u)) {
                assert(avoid_step(&trial,101,-1,1,&s,&l,&r) && !trial.stripe_state && l==r && l>0);
                continue;
            }
            assert(avoid_step(&trial,101,-1,1,&s,&l,&r) && trial.stripe_state && r>l);
            trial.heading_rad=0; trial.lateral_mm=0;
            sensor_select(&s,4u);
            assert(!avoid_step(&trial,102,-1,1,&s,&l,&r));
            assert(trial.state==AVOID_NORMAL && trial.completed==1 && trial.handoff_guard);
        }
        {
            /* 起始 78 度姿态第一次见线时仍要求基本回正，不能提前交回。 */
            avoid_t strict=a;
            strict.state=AVOID_BACK; strict.stripe_state=1;
            strict.heading_rad=-0.40f; strict.lateral_mm=15;
            strict.line_seen_tick=100; strict.encoder_tick=100;
            sensor_select(&s,2u);
            assert(avoid_step(&strict,105,-1,1,&s,&l,&r));
            assert(strict.state==AVOID_BACK && !strict.completed);
        }
    } else if (!strcmp(argv[1],"verify-at-limit")) {
        avoid_t a, lost; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_SEEK; a.encoder_frame=total_frame;
        a.encoder_tick=a.entered=100;
        a.pose_l=a.pose_r=s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            340u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        sensor_select(&s,4);
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.rejoin==REJOIN_VERIFY);
        lost=a;
        s_encoder_total[AT8236_CH_FL]+=250;
        s_encoder_total[AT8236_CH_FR]+=250;
        ++total_frame;
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && l>0 && r>0);
        sensor_select(&s,0);
        assert(avoid_step(&lost,101,-1,1,&s,&l,&r) && !l && !r && lost.state==AVOID_FAILED);
        sensor_select(&s,4);
        s_encoder_total[AT8236_CH_FL]+=320;
        s_encoder_total[AT8236_CH_FR]+=320;
        ++total_frame;
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_NORMAL);
    } else if (!strcmp(argv[1], "rejoin-steering")) {
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned t;
        avoid_init(&a);a.state=AVOID_SEEK;a.encoder_frame=total_frame;
        a.progressed=a.encoder_tick=100;
        a.start_l=a.pose_l=(uint32_t)s_encoder_total[AT8236_CH_FL];
        a.start_r=a.pose_r=(uint32_t)s_encoder_total[AT8236_CH_FR];
        mid_valid=1;mid_mask=6;mid_error=0;
        sensor_select(&s,16);
        for(t=100;t<110;t++) {
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));
            assert(a.state==AVOID_SEEK && l>r && r<0);
        }
        sensor_select(&s,4);
        for(t=110;t<117;t++) {
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));
            assert(a.state==AVOID_SEEK && l==r && l>0);
        }
        s_encoder_total[AT8236_CH_FL]+=560;
        s_encoder_total[AT8236_CH_FR]+=560;
        ++total_frame;
        assert(avoid_step(&a,117,-1,1,&s,&l,&r));
        assert(a.state==AVOID_NORMAL && a.completed==1);
        a.state=AVOID_SEEK;a.entered=0;a.rejoin=REJOIN_ALIGN;a.seen_error=-100;
        a.seen_heading=a.heading_rad;
        a.centered=0;mid_mask=mid_valid=0;sensor_select(&s,0);
        for(t=118;t<132;t++) {
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));assert(l+r==0);
        }
        assert(avoid_step(&a,132,-1,1,&s,&l,&r));
        assert(avoid_step(&a,133,-1,1,&s,&l,&r));
        assert(a.state==AVOID_SEEK && l+r>0);
    } else if (!strcmp(argv[1], "rejoin-memory")) {
        avoid_t a; sensor_t s={0}; int16_t l=0,r=0;
        avoid_init(&a); a.state=AVOID_SEEK; a.encoder_tick=100;
        mid_valid=1;mid_mask=6;mid_error=0;
        sensor_select(&s,2);
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.rejoin==REJOIN_ALIGN && l<r);
        s_encoder_total[AT8236_CH_FL]-=60;s_encoder_total[AT8236_CH_FR]+=60;
        ++total_frame; sensor_select(&s,4);
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && a.rejoin==REJOIN_VERIFY);
        assert(!a.forward_counts && !a.seen_error);
        /* 车头继续向左扫过中心，前排和中排落入间隙，须向右回扫。 */
        a.heading_rad+=0.06f;
        sensor_select(&s,0);mid_valid=mid_mask=0;
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.rejoin==REJOIN_ALIGN && l>0 && r<0);
        sensor_select(&s,4);mid_valid=1;mid_mask=6;
        assert(avoid_step(&a,103,-1,1,&s,&l,&r) && a.rejoin==REJOIN_VERIFY && !a.completed);
    } else if (!strcmp(argv[1], "wall-turn")) {
        avoid_t a; sensor_t s={0}; int16_t l=100,r=100;
        avoid_init(&a);mid_valid=1;mid_mask=6;mid_error=0;s.raw=8;
        assert(avoid_step(&a,1,2,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,2,2,0,&s,&l,&r) && a.state==AVOID_LEFT);
        assert(avoid_step(&a,25,20,0,&s,&l,&r) && l<0 && r>0);
        avoid_init(&a); a.state=AVOID_INWARD;
        assert(avoid_step(&a,40,5,1,&s,&l,&r) && !l && !r && a.state==AVOID_FAILED);
    } else if (!strcmp(argv[1], "avoid-turn-angle")) {
        avoid_t a; sensor_t s={0}; int16_t l,r; int cm;
        for (cm=2; cm<=(int)OBSTACLE_STOP_CM; cm++) {
            avoid_init(&a);
            a.state=AVOID_CONFIRM;
            assert(avoid_step(&a,1,(int16_t)cm,1,&s,&l,&r) && a.state==AVOID_LEFT);
            assert(a.leg_angle>=AVOID_LEG_MIN_RAD && a.leg_angle<=AVOID_LEG_MAX_RAD);
            if(cm==(int)OBSTACLE_STOP_CM) assert(a.leg_angle==AVOID_LEG_MIN_RAD);
            if(cm==2) assert(a.leg_angle==AVOID_LEG_MAX_RAD);
        }
    } else if (!strcmp(argv[1], "side-gap-roll")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_BYPASS; a.sweep_cycle_min_cm=0;
        assert(avoid_step(&a,1,-1,1,&s,&l,&r) && l==AVOID_RETURN_EXTRA_SPEED && r==l);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            AVOID_HALF_BODY_MM*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+1;
        ++total_frame;
        a.sweep_cycle_done=1;
        assert(avoid_step(&a,10,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_BYPASS);
        assert(avoid_step(&a,11,-1,1,&s,&l,&r) && a.state==AVOID_BYPASS);
        a.sweep_cycle_done=1;
        assert(avoid_step(&a,12,-1,1,&s,&l,&r) && a.state==AVOID_INWARD);
    } else if (!strcmp(argv[1], "half-body-bypass")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        unsigned mm;
        avoid_init(&a); a.state=AVOID_BYPASS;
        for(mm=1;mm<=AVOID_HALF_BODY_MM;mm++) {
            unsigned counts=(mm*ENCODER_COUNTS_PER_WHEEL_REV+WHEEL_CIRCUMFERENCE_MM_Q-1u)
                            /WHEEL_CIRCUMFERENCE_MM_Q;
            s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=counts;
            ++total_frame;
            assert(avoid_step(&a,100+mm,-1,1,&s,&l,&r));
            if(mm<AVOID_HALF_BODY_MM) assert(a.state==AVOID_BYPASS && l>0 && r>0);
        }
        assert(a.state==AVOID_BYPASS && !l && !r);
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=20;
        assert(avoid_step(&a,206,-1,1,&s,&l,&r) && a.state==AVOID_BYPASS && l>0 && r>0);
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=90;
        assert(avoid_step(&a,207,-1,1,&s,&l,&r) && a.state==AVOID_INWARD && !l && !r);
    } else if (!strcmp(argv[1], "bypass-echo")) {
        avoid_t a; sensor_t s={0}; int16_t l=0,r=0;
        avoid_init(&a); a.state=AVOID_BYPASS; a.encoder_tick=100;
        assert(avoid_step(&a,100,10,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,101,-1,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,107,40,0,&s,&l,&r) && l>0 && r>0);
        assert(avoid_step(&a,114,10,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,121,10,0,&s,&l,&r) && !l && !r && a.state==AVOID_FAILED);
    } else if (!strcmp(argv[1], "inner-obstacle")) {
        run(2,6,40);
        next_echo=14;run(2,6,7);
        assert(g_car.avoid.state==AVOID_CONFIRM);
        next_echo=13;run(2,6,1);
        assert(g_car.avoid.state==AVOID_LEFT);
    } else if (!strcmp(argv[1],"inward-query")) {
        g_car.avoid.state=AVOID_INWARD;
        g_car.avoid.encoder_tick=100;
        avoid_command_tick=110;
        assert(!encoder_query_due(109,100));
        assert(!encoder_query_due(110,100));
        assert(encoder_query_due(111,100));
        assert(!encoder_query_due(119,111));
        assert(encoder_query_due(120,111));
        assert(!encoder_query_due(126,120));
        assert(encoder_query_due(127,120));
        avoid_command_tick=140;
        assert(encoder_query_due(140,127));
        g_car.avoid.encoder_tick=141;
        assert(!encoder_query_due(147,140));
        assert(encoder_query_due(150,140));
    } else if (!strcmp(argv[1],"inward-resume-back")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_INWARD;
        a.entered=a.encoder_tick=100; a.encoder_frame=total_frame;
        a.heading_rad=-a.leg_angle;
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && l>0 && r<0);
        assert(avoid_step(&a,125,-1,1,&s,&l,&r) && !l && !r);
        s_encoder_total[AT8236_CH_FL]+=100;
        s_encoder_total[AT8236_CH_FR]-=100;
        ++total_frame;
        assert(avoid_step(&a,155,-1,1,&s,&l,&r));
        assert(a.state==AVOID_BACK && !l && !r);
    } else if (!strcmp(argv[1],"inward-retry") || !strcmp(argv[1],"inward-offline")) {
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned t;
        avoid_init(&a); a.state=AVOID_INWARD; a.settling=1;
        a.entered=a.encoder_tick=100;
        a.encoder_frame=total_frame;
        assert(avoid_can_wait_encoder(a.state));
        for(t=101;t<190;t++) {
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));
            assert(a.state==AVOID_INWARD && !l && !r);
        }
        if (!strcmp(argv[1],"inward-offline")) {
            assert(avoid_step(&a,500,-1,1,&s,&l,&r));
            assert(a.failed_stage==AVOID_INWARD && !l && !r && !strcmp(a.failure,"NO ENC"));
        } else {
            ++total_frame;
            assert(avoid_step(&a,190,-1,1,&s,&l,&r) && l>0 && r<0);
            for(t=191;t<290;t++) {
                assert(avoid_step(&a,t,-1,1,&s,&l,&r) && a.state==AVOID_INWARD);
                if(t>=215) assert(!l && !r);
                else assert(l>0 && r<0);
            }
            s_encoder_total[AT8236_CH_FL]+=200;
            s_encoder_total[AT8236_CH_FR]-=200;
            ++total_frame;
            assert(avoid_step(&a,290,-1,1,&s,&l,&r) && l>0 && r<0);
            assert(a.heading_rad < -0.1f && a.state==AVOID_INWARD);
        }
    } else if (!strcmp(argv[1], "return-wheel")) {
        avoid_t a; sensor_t s={0}; int16_t l=0,r=0; unsigned t;
        avoid_init(&a); a.state=AVOID_INWARD;
        for (t=1;t<=55;t++) {
            ++total_frame;
            if (t>21) s_encoder_total[AT8236_CH_FL]+=10;
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));
        }
        assert(a.state==AVOID_INWARD && l==AVOID_PIVOT_SPEED && r==-AVOID_RETURN_ASSIST);
        s_encoder_total[AT8236_CH_FR]-=12; ++total_frame;
        assert(avoid_step(&a,56,-1,1,&s,&l,&r) && r==-AVOID_PIVOT_SPEED);
        for(t=57;t<=130;t++) {
            ++total_frame;s_encoder_total[AT8236_CH_FL]+=10;
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));
        }
        assert(a.failed_stage==AVOID_INWARD && !strcmp(a.failure,"NO MOVE R") && !l && !r);
    } else if (!strcmp(argv[1], "smooth-offset")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_LEFT; a.heading_rad=a.leg_angle;
        assert(avoid_step(&a,30,-1,1,&s,&l,&r) && a.state==AVOID_OFFSET);
        assert(avoid_step(&a,35,-1,1,&s,&l,&r) && !l && !r);
        ++total_frame;
        assert(avoid_step(&a,36,-1,1,&s,&l,&r) && l>0 && r>0);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            AVOID_OFFSET_MM*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+1;
        ++total_frame;
        assert(avoid_step(&a,46,-1,1,&s,&l,&r) && a.state==AVOID_PARALLEL && l>0 && r>0);
        assert(avoid_step(&a,47,-1,1,&s,&l,&r) && l>0 && r>0);
    } else if (!strcmp(argv[1], "s3-start")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_OFFSET; a.encoder_frame=total_frame;
        a.watched=3; a.mark_l=a.mark_r=0;
        s_encoder_total[AT8236_CH_FR]=10; ++total_frame;
        assert(avoid_step(&a,50,-1,1,&s,&l,&r) && l==AVOID_RETURN_ASSIST && r>0);
        assert(avoid_step(&a,75,-1,1,&s,&l,&r) && a.state==AVOID_OFFSET && !l && !r);
        ++total_frame;
        assert(avoid_step(&a,76,-1,1,&s,&l,&r) && a.state==AVOID_FAILED &&
               !strcmp(a.failure,"NO MOVE L") && !l && !r);
    } else if (!strcmp(argv[1], "s4-feedback") || !strcmp(argv[1], "s5-feedback") ||
               !strcmp(argv[1], "s3-feedback")) {
        avoid_t a, disconnected; sensor_t s={0}; int16_t l,r;
        avoid_state_t stage = !strcmp(argv[1],"s3-feedback") ? AVOID_OFFSET :
                              !strcmp(argv[1],"s5-feedback") ? AVOID_BYPASS : AVOID_PARALLEL;
        avoid_init(&a); a.state=stage; a.side_clear=1;
        a.sweep_cycle_min_cm = stage==AVOID_PARALLEL ? 0 : 20;
        a.heading_rad=0.4f; a.encoder_tick=100; a.encoder_frame=total_frame;
        assert(avoid_step(&a,180,-1,1,&s,&l,&r) && a.state==stage && !l && !r);
        disconnected=a;
        assert(avoid_step(&disconnected,500,-1,1,&s,&l,&r) &&
               disconnected.state==AVOID_FAILED && !strcmp(disconnected.failure,"NO ENC") && !l && !r);
        ++total_frame;
        assert(avoid_step(&a,205,-1,1,&s,&l,&r) && a.state==stage && l>0);
        assert(stage==AVOID_PARALLEL ? r<0 : r>0);
    } else if (!strcmp(argv[1], "left-pivot-lag")) {
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_LEFT; a.leg_angle=1.0f;
        a.watched=3; a.moved_r=a.encoder_tick=90; a.encoder_frame=total_frame;
        assert(avoid_step(&a,90,-1,1,&s,&l,&r) && l==-AVOID_PIVOT_ASSIST && !r);
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_LEFT);
        s_encoder_total[AT8236_CH_FL]-=15; ++total_frame;
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_LEFT && l<0 && r>0);
    } else if (!strcmp(argv[1], "single-obstacle")) {
        obstacle_target = 1; obstacle_course(0, 0, 0);
    } else if (!strcmp(argv[1], "encoder-jump") || !strcmp(argv[1], "jump-recovery")) {
        avoid_t a; sensor_t s = {0}; int16_t l=105,r=-105;
        avoid_init(&a); a.state=AVOID_LEFT; a.encoder_frame=total_frame;
        a.start_l=a.start_r=a.pose_l=a.pose_r=100;
        a.encoder_tick=100;
        s_encoder_total[AT8236_CH_FL]=50000;
        s_encoder_total[AT8236_CH_FR]=120;
        ++total_frame;
        assert(avoid_step(&a,100,-1,1,&s,&l,&r));
        assert(a.state==AVOID_LEFT && !l && !r && a.pose_l==100);
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && a.jump_frames==1);
        if (!strcmp(argv[1],"jump-recovery")) {
            s_encoder_total[AT8236_CH_FL]=120;
            ++total_frame;
            assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_LEFT && !a.jump_frames);
            return 0;
        }
        ++total_frame; assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_LEFT);
        ++total_frame; assert(avoid_step(&a,103,-1,1,&s,&l,&r));
        assert(a.state==AVOID_FAILED && !strcmp(a.failure,"ENC JUMP"));
        assert(l==0 && r==0 && a.heading_rad==0 && a.lateral_mm==0);
        assert(a.jump_l==50000 && a.jump_r==120 && a.start_l==100);
    } else if (!strcmp(argv[1], "obstacle-edge-entry") || !strcmp(argv[1], "obstacle-white-entry")) {
        int bits = !strcmp(argv[1],"obstacle-edge-entry") ? 16 : 0;
        run(4,6,25);
        next_echo=15; run(bits,0,1);
        assert(g_car.avoid.state==AVOID_CONFIRM);
        run(bits,0,6); next_echo=15; run(bits,0,1);
        assert(g_car.avoid.state==AVOID_LEFT);
    } else if (!strcmp(argv[1],"tx-queue")) {
        unsigned n;
        capture_serial=1;
        bluetooth_send_str("one");
        assert(bluetooth_tx_empty());
        bluetooth_send_str("\r\n");
        assert(!bluetooth_tx_empty() && serial_size==0);
        for(n=0;n<300;n++) bluetooth_send_str("Z");
        bluetooth_send_str("\n");
        bluetooth_send_str("two\r\n");
        while (!bluetooth_tx_empty()) tx_ready();
        assert(tx_dropped==1 && !strcmp(serial_output,"one\r\ntwo\r\n"));
        g_car.max_control_us=987; g_car.missed_ticks=5;
        bluetooth_command("TIMING");
        while (!bluetooth_tx_empty()) tx_ready();
        assert(strstr(serial_output,"MAX_US=987 MISS=5 TX_DROP=1\r\n"));
    } else if (!strcmp(argv[1], "serial-gain")) {
        capture_serial = 1;
        bluetooth_command("KP=-999999999999999");
        while (!bluetooth_tx_empty()) tx_ready();
        assert(g_car.pid.kp_q8 == -2000 && strstr(serial_output, "KP=-2000 "));
        bluetooth_command("KP=23x");
        while (!bluetooth_tx_empty()) tx_ready();
        assert(g_car.pid.kp_q8 == -2000 && strstr(serial_output, "ERR"));
    } else if (!strcmp(argv[1], "odom-wrap")) {
        odom_t odom;
        odom_reset(&odom);
        odom.enc_last = 0x7fffffffu;
        odom_update(&odom, (-2147483647 - 1));
        odom_update(&odom, 2147483647);
        assert(odom.enc_abs_accum == 2u);
    } else if (!strcmp(argv[1], "sonar-monitor")) {
        before = trace_count;
        capture_serial = 1;
        measured_cm = 103;
        bluetooth_command("SONAR ON");
        while (!bluetooth_tx_empty()) tx_ready();
        measured_cm = 25;
        run(4, 6, 100);
        assert(!strcmp(serial_output, "CM=103 STATE=0 DONE=0\r\n"
            "CM=25 STATE=0 DONE=0\r\nCM=25 STATE=0 DONE=0\r\n"));
        assert(trace_count == before + 50 && wheel[0] == TRACK_REFERENCE_SPEED);
        serial_size = 0;
        bluetooth_command("SONAR OFF");
        while (!bluetooth_tx_empty()) tx_ready();
        bluetooth_command("SONAR");
        while (!bluetooth_tx_empty()) tx_ready();
        run(4, 6, 2);
        assert(strstr(serial_output, "SONAR OFF\r\nCM=25 STATE=0 DONE=0\r\n") == serial_output);
        assert(strchr(serial_output, ','));
    } else if (!strcmp(argv[1], "parallel-line") || !strcmp(argv[1], "false-exit") ||
               !strcmp(argv[1], "nearby-false-exit")) {
        int no_exit = strcmp(argv[1], "parallel-line") != 0;
        obstacle_course(no_exit, no_exit, !strcmp(argv[1], "nearby-false-exit") ? 2 : 1);
    } else if (!strcmp(argv[1],"one-obstacle-100ms")) {
        encoder_period = 100u / CONTROL_PERIOD_MS;
        obstacle_target = 1;
        obstacle_course(0,0,0);
    } else if (!strcmp(argv[1], "obstacles") || !strcmp(argv[1], "obstacle-gap") ||
        !strcmp(argv[1], "obstacle-no-exit")) {
        obstacle_course(strcmp(argv[1], "obstacles") != 0, !strcmp(argv[1], "obstacle-no-exit"), 0);
    } else if (!strcmp(argv[1], "turn-stall") || !strcmp(argv[1], "turn-release") ||
               !strcmp(argv[1], "arc-stall") || !strcmp(argv[1], "turn-stale")) {
        int arc = !strcmp(argv[1], "arc-stall");
        int release = !strcmp(argv[1], "turn-release");
        int stale = !strcmp(argv[1], "turn-stale");
        int peak = 0, normal_inner;
        /* Allow the commanded reversal ramp to settle before measuring baseline. */
        run(arc ? 2 : 1, 6, 90);
        normal_inner = abs_i16(wheel[0]);
        /* 左后卡住，其余三轮正常。使用实车100ms回传周期。 */
        for (i = 0; i < 100; i++) {
            if (i % 10 == 0 && !(stale && i >= 40)) {
                s_encoder_total[AT8236_CH_FR] += 70;
                s_encoder_total[AT8236_CH_RR] += 70;
                s_encoder_total[AT8236_CH_FL] -= 70;
                if (release && i >= 50) s_encoder_total[AT8236_CH_RL] -= 70;
                total_frame++;
            }
            run(arc ? 2 : 1, 6, 1);
            if (abs_i16(wheel[0]) > peak) peak = abs_i16(wheel[0]);
        }
        /* 急转已达到单轮上限时不能再提速，仍须执行下面的堵转保护。 */
        if (normal_inner == CORNER_WHEEL_LIMIT && !arc) assert(peak == normal_inner);
        else assert(peak > normal_inner);
        if (release || stale) {
            assert(!message && abs_i16(wheel[0]) == normal_inner);
            run(4, 6, 80);
            assert(!message && abs_i16(wheel[0]-TRACK_REFERENCE_SPEED)<=1 && abs_i16(wheel[1]-TRACK_REFERENCE_SPEED)<=1);
        } else {
            assert(message && !strcmp(message, "STALL B") && !wheel[0] && !wheel[1]);
            run(0, 0, 250);
            assert(!strcmp(message, "STALL B") && !wheel[0] && !wheel[1]);
        }
    } else if (!strcmp(argv[1], "turn-inner-gap")) {
        run(4,6,20); run(1,2,15);
        for (i=0; i<80; i++) { run(2,2,3); run(0,0,1); }
        run(4,6,40);
        assert(!message && wheel[0]>0 && wheel[1]>0);
    } else if (!strcmp(argv[1], "staggered-gap")) {
        next_echo = 45; run(4, 6, 1);
        run(0, 6, 7); /* 前排先出线，中排两只内探头仍压住原线 */
        assert(g_car.avoid.state == AVOID_GAP_APPROACH && wheel[0] > 0 && wheel[1] > 0);
        for (i = 0; i < 220 && !message; i++) {
            total_frame++; next_echo = OBSTACLE_STOP_CM; run(0, 0, 7);
            total_frame++; next_echo = 31; run(0, 0, 7);
        }
        assert(message && !strcmp(message, "TIMEOUT") && !wheel[0] && !wheel[1]);
    } else if (!strcmp(argv[1], "pivot-end")) {
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 7); next_echo = OBSTACLE_STOP_CM; run(4, 6, 1);
        for (i = 0; i < 28; i++) { total_frame++; run(0, 0, 1); }
        /* 使用当前几何目标，模拟距离转完还差约 8 mm 的轮缘行程。 */
        { int count=(int)((g_car.avoid.leg_angle*AVOID_TRACK_MM*0.5f-8.0f)
                         *ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q);
          s_encoder_total[AT8236_CH_FL]-=count;
          s_encoder_total[AT8236_CH_FR]+=count; }
        total_frame++; run(0, 0, 1);
        assert(wheel[1] == AVOID_PIVOT_SPEED * 4 / 5);
        for (i = 0; i < 30; i++) { total_frame++; run(0, 0, 1); }
        assert(wheel[1] == AVOID_PIVOT_ASSIST);
        s_encoder_total[AT8236_CH_FL] -= 20;
        s_encoder_total[AT8236_CH_FR] += 20;
        total_frame++; run(0, 0, 1);
        assert(wheel[1] == AVOID_PIVOT_SPEED * 4 / 5);
    } else if (!strcmp(argv[1], "pivot-assist")) {
        next_echo = 31; run(4, 6, 1);
        assert(wheel[0] > 0 && g_car.avoid.state == AVOID_NORMAL);
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 7);
        assert(wheel[0] > 0 && g_car.avoid.state == AVOID_CONFIRM);
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 1);
        /* 模拟刚离线，板仍回传，但橡胶轮起步较重。 */
        for (i=0; i<52; i++) { total_frame++; run(0, 0, 1); }
        assert(g_car.avoid.state == AVOID_LEFT && wheel[1] == AVOID_PIVOT_ASSIST);
        for (i=0; i<65; i++) { total_frame++; run(0, 0, 1); }
        assert(!wheel[0] && !wheel[1] && !strcmp(message,"NO MOVE LR"));
    } else if (!strcmp(argv[1], "obstacle-fail")) {
        next_echo = OBSTACLE_BRAKE_CM; run(4, 6, 1);
        assert(wheel[0] == 0 && g_car.avoid.state == AVOID_CONFIRM);
        run(4, 6, 5); assert(g_car.avoid.state == AVOID_CONFIRM);
        next_echo = 0; run(4, 6, 40); assert(wheel[0] > 0 && g_car.avoid.state == AVOID_NORMAL);
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 7); next_echo = OBSTACLE_STOP_CM; run(0, 0, 130);
        assert(!message && g_car.avoid.state == AVOID_LEFT && !wheel[0] && !wheel[1]);
        run(0,0,280);
        assert(message && !strcmp(message, "NO ENC") && g_car.avoid.completed == 0);
        capture_serial = 1;
        bluetooth_command("SONAR");
        while (!bluetooth_tx_empty()) tx_ready();
        assert(strstr(serial_output, "STATE=10 DONE=0 AT=2 WHY=NO ENC"));
        assert(wheel[0] == 0 && wheel[1] == 0);
    } else if (!strcmp(argv[1], "memory")) {
        sensor_t front = {0};
        const front_record_t *past = 0;
        uint8_t usable;
        int pulses = 0;
        /* 先向前走，前排由左切换到右；中排在相同里程位置仍应选左线。 */
        for (i = 0; i <= 30; ++i) {
            sensor_select(&front, i < 15 ? 1u : 16u);
            s_encoder_total[AT8236_CH_FL] = s_encoder_total[AT8236_CH_FR] = pulses;
            total_frame++;
            g_control_ticks += 10;
            past = front_at_middle(&front, PATH_FORWARD);
            if (i < 20) assert(!past);
            pulses += 62; /* 每前进约5mm更新一次，模拟有效的累计编码器帧。 */
        }
        assert(past && past->mask == 1 && past->error == -200);
        mid_mask = 9; mid_valid = 0;
        assert(estimate_middle(&front, past, &usable) == -150 && usable);
        /* 旋转中仍收到大约100mm的轮缘行程，但前进里程应冻结；
         * 若把它当成平移，恢复时会错误选到后半段的右线。 */
        for (i = 0; i < 10; ++i) {
            s_encoder_total[AT8236_CH_FL] -= 124;
            s_encoder_total[AT8236_CH_FR] += 124;
            total_frame++;
            g_control_ticks += 10;
            assert(!front_at_middle(&front, PATH_TURN));
        }
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 指令已转正，尚无新帧 */
        total_frame++;
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 中排两簇：不能确认 */
        mid_mask = 8; mid_valid = 1; mid_error = 150;
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 实测右侧，拒绝旧左线 */
        mid_mask = 1; mid_error = -150;
        past = front_at_middle(&front, PATH_FORWARD);
        assert(past && past->before_turn && past->error == -200);
        g_control_ticks += 40;
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 回传中断：旧路段不能继续套用 */
        assert(!front_at_middle(&front, PATH_RESET));
    } else if (!strcmp(argv[1], "turn-memory")) {
        /* 通过正式控制入口重演：直线、外侧压线、原地转向、前排依次回中。
         * 每100ms回传一次累计编码器，转向时按左右轮各自的符号积分。 */
        int fl = 0, fr = 0;
        for (i = 0; i < 450 && !g_car.path_resumed; ++i) {
            int front = i < 280 ? 4 : i < 330 ? 1 : i < 350 ? 2 : 4;
            fl += wheel[0] / 30;
            fr += wheel[1] / 30;
            if (i % 10 == 0) {
                s_encoder_total[AT8236_CH_FL] = fl;
                s_encoder_total[AT8236_CH_FR] = fr;
                total_frame++;
            }
            run(front, 6, 1);
            if (i == 279) assert(g_car.path_matches && !g_car.path_resumed);
            if (i == 329) assert(wheel[0] < 0 && wheel[1] > 0 && !g_car.path_resumed);
        }
        assert(g_car.path_resumed && i > 350 && wheel[0] > 0 && wheel[1] > 0);
    } else if (!strcmp(argv[1], "driver")) {
        const char *p = "$motor_4ch_encoder_total:-1,2,-3,4!$MOTOR_4CH_Encoder_20ms:5,6,7,8!";
        while (*p) encoder_rx_byte(*p++);
        at8236_poll(); at8236_poll();
        assert(at8236_encoder_total(2)==-3 && at8236_encoder_20ms(0)==5);
        p = "$MOTOR_4CH_Encoder_Total: -1, +2, -3, 4 !";
        while (*p) encoder_rx_byte(*p++);
        at8236_poll();
        assert(at8236_encoder_frame() == 2 && at8236_rx_bytes() > 0);
        capture_serial = 1;
        bluetooth_command("ENC");
        while (!bluetooth_tx_empty()) tx_ready();
        assert(strstr(serial_output, " TOTAL=2 LAST=$MOTOR_4CH_Encoder_Total: -1, +2, -3, 4 !"));
        p = "$MOTOR_4CH_Encoder_Total:111,2,3!";
        while (*p) encoder_rx_byte(*p++);
        at8236_poll();
        assert(at8236_encoder_total(0)==-1);
        /* 主循环忙时，运动命令的普通应答不能把唯一的累计帧挤掉。 */
        p = "$MOTOR_4CH_Encoder_Total:10,20,30,40!";
        while (*p) encoder_rx_byte(*p++);
        for (i=0;i<16;i++) {
            p="$OK!"; while (*p) encoder_rx_byte(*p++);
        }
        at8236_poll();
        assert(at8236_encoder_total(0)==10 && at8236_encoder_frame()==3);
        for (i=0;i<10;i++) {
            p="$OK!"; while (*p) encoder_rx_byte(*p++);
        }
        p="$MOTOR_4CH_Encoder_Total:11,21,31,41!";
        while (*p) encoder_rx_byte(*p++);
        at8236_poll();
        assert(at8236_encoder_total(0)==11 && at8236_encoder_frame()==4);
        at8236_set_axles(-90,120,TRACK_SPEED_LIMIT+45,-TRACK_SPEED_LIMIT-25);
        assert(wheel[0]==-90 && wheel[1]==120 && wheel[2]==TRACK_SPEED_LIMIT && wheel[3]==-TRACK_SPEED_LIMIT);
    } else if (!strcmp(argv[1], "pace")) {
        assert(wheel[0] == TRACK_REFERENCE_SPEED);
        run(2, 2, 40);
        for (i = 0; i < 10; i++) {
            run(4, 6, 15);
            /* 回正阶段保留差速，检查车身前进量，不将外轮当成车身速度。 */
            assert(wheel[0]>0 && wheel[1]>0 && wheel[0]+wheel[1] <= 2*TRACK_REFERENCE_SPEED);
            run(2, 2, 10);
        }
        run(4, 6, 80);
        assert(wheel[0] == TRACK_REFERENCE_SPEED);
        run(31, 15, 10); run(4, 6, 100);
        assert(stage() == 1 && wheel[0] == TRACK_REFERENCE_SPEED && wheel[1] == wheel[0]);
    } else if (!strcmp(argv[1], "rear")) {
        assert(wheel[0] == TRACK_REFERENCE_SPEED && wheel[1] == wheel[0]);
        run(4, 1, 30); /* 前排居中，中排见左线：车头朝左，两侧差速向右回正 */
        assert(wheel[0] > wheel[1] && wheel[1] > 0);
        run(4, 8, 30);
        assert(wheel[0] < wheel[1] && wheel[0] > 0);
        run(2, 8, 30); /* 左内探头持续压线：前排决定向左跟弧 */
        assert(wheel[0] < wheel[1] && wheel[0] > 0);
        run(4, 6, 60);
        assert(wheel[0] == TRACK_REFERENCE_SPEED && wheel[1] == wheel[0]);
    } else if (!strcmp(argv[1], "loss")) {
        run(2, 2, 20);
        run(0, 0, 12);
        run(8, 4, 40);
        assert(!message && wheel[0] > wheel[1]);
        run(0, 0, 230);
        assert(message && !strcmp(message, "LOST LINE"));
        before = trace_write;
        run(0, 0, 900);
        assert(before == trace_write);
        for (i=0; i<4; ++i) assert(wheel[i] == 0);
    } else if (!strcmp(argv[1], "center")) {
        /* 左外→左内不能放行；中央闪一下也不能放行。左右镜像复测。 */
        int side;
        for (side = -1; side <= 1; side += 2) {
            int edge = side < 0 ? 1 : 16;
            int near = side < 0 ? 2 : 8;
            run(edge, 6, 90);
            assert(wheel[0] * side > 0 && wheel[1] * side < 0);
            assert(wheel[0] + wheel[1] == 0);
            run(near, 6, 26);
            assert(wheel[0]>0 && wheel[1]>0 && (wheel[0]-wheel[1])*side>0);
            run(4, 6, 2); run(near, 6, 15);
            assert(wheel[0]>0 && wheel[1]>0 && (wheel[0]-wheel[1])*side>0);
            run(4, 6, 100);
            assert(!message && wheel[0] == wheel[1] && wheel[0] > 0);
        }
    } else if (!strncmp(argv[1],"video-",6) || !strcmp(argv[1],"instant-cross") || !strncmp(argv[1],"return-test-",12) || !strcmp(argv[1], "junctions") || !strcmp(argv[1], "short-ring") ||
               !strcmp(argv[1], "post-ring-obstacle")) {
        run(15, 6, 12); run(4, 6, 30);
        assert(stage() == 0);
        if (!strcmp(argv[1],"instant-cross")) {
            int speed = (wheel[0]+wheel[1])/2;
            run(31,0,1);
            for (i=0;i<16;i++) {
                assert(wheel[0]==speed && wheel[1]==speed && speed>0);
                run(4,6,1);
            }
            run(4,6,74);
        } else {
            /* 斜穿时保留横扫判断。 */
            run(15, 6, 3); run(14, 6, 1); run(30, 6, 3); run(4, 6, 90);
        }
        assert(stage() == 1);
        run(5, 6, 7); run(4, 6, 8); run(5, 6, 10);
        assert(stage() == 4);
        /* 在入圆保护时间内已走过清晰单线。随后单线之间夹有宽线，
         * 若要求3秒后再连续清晰300ms，本圈出口会一直不开放。 */
        run(4, 6, 180);
        for (i=0; i<24; ++i) { run(2, 2, 7); run(7, 6, 4); }
        assert(stage() == 4);
        assert(!strncmp(ring_label,"RING ARM",8));
        run(5,0,4); /* 左一＋中央，和入环相同；中排空白，轮程未更新。 */
        assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));
        advance_mm(SENSOR_ROW_GAP_MM/2u+1u); run(4,6,20); run(5,0,4);
        assert(stage()==5 && !strncmp(ring_label,"RING OUT",8));
        run(4, 6, 80);
        advance_mm(160); run(4,6,2);
        /* 上环交点：斜穿，中央短暂露出，再扫到同一片黑线。 */
        if (!strcmp(argv[1],"video-sweep-exit")) {
            unsigned seq[]={4,5,4,6,4,12,4,20,4,4};
            run(28,6,1); run(7,6,1); run(4,6,110);
            run(20,0,1); run(12,0,1); run(6,0,1); run(5,0,1);
            run(0,0,1); run(6,0,1); run(12,0,1); run(20,0,1);
            assert(!strncmp(ring_label,"R7 SEEK",7));
            run(8,0,12); run(4,0,8); run(5,0,2); run(6,0,2);
            assert(wheel[0]>wheel[1] && !strncmp(ring_label,"R7 SEEK",7));
            run(8,0,2);
            for(i=0;i<10;i++){front_bits=seq[i]; SysTick_Handler();}
            control_step();
            assert(!strncmp(ring_label,"R7 RETURN",9));
            run(2,0,8); assert(wheel[0]<wheel[1]);
            return 0;
        }
        if (!strcmp(argv[1],"video-late-x")) {
            run(28,6,1); run(7,6,1);
            run(4,6,3); run(8,6,9);
            assert(wheel[0]-wheel[1]>=160);
            run(4,6,95);
            assert(stage()==7 && wheel[0]==SMALL_LOOP_SPEED);
            run(4,6,380); run(31,6,2); run(4,6,30);
            assert(stage()==7 && !message);
            advance_mm(160);
            for (i=0;i<90;i++) {
                int mean=(wheel[0]+wheel[1])/2, delta=wheel[0]-wheel[1];
                run(i>=30 && i<43 ? 8 : 4,6,1);
                assert(wheel[0]+wheel[1]<=2*SMALL_LOOP_SPEED);
                assert((wheel[0]+wheel[1])/2<=mean+4);
                assert(abs_i16(wheel[0]-wheel[1]-delta)<=16);
            }
            run(31,6,4);
            assert(stage()==8);
            return 0;
        }
        if (!strcmp(argv[1],"video-timeout")) {
            run(28,6,1); run(7,6,1);
            assert(!strncmp(ring_label,"R6 LOOP",7));
            run(4,6,99);
            assert(!strncmp(ring_label,"R6 LOOP",7) && wheel[0]==SMALL_LOOP_SPEED);
            run(4,6,1);
            assert(!strncmp(ring_label,"R7 SEEK",7) && wheel[0]==SMALL_LOOP_SPEED);
            for (i=0;i<32;i++) {
                run(8,6,1);
                assert(wheel[0]+wheel[1]==2*SMALL_LOOP_SPEED);
                assert(wheel[0]<=TRACK_SPEED_LIMIT && wheel[1]<=TRACK_SPEED_LIMIT);
            }
            assert(wheel[0]-wheel[1]>=160);
            for (i=0;i<405;i++) {
                run(4,6,1);
                assert(wheel[0]+wheel[1]<=2*SMALL_LOOP_SPEED);
            }
            assert(wheel[0]==SMALL_LOOP_SPEED && wheel[1]==wheel[0]);
            assert(!strncmp(ring_label,"R7 SEEK",7));
            run(7,6,1); run(28,6,1); run(4,6,3);
            assert(stage()==7 && !strncmp(ring_label,"R7 RETURN",9));
            advance_mm(160); run(4,6,20); run(31,6,4); assert(stage()==8);
            return 0;
        } else if (!strcmp(argv[1],"video-fast") || !strcmp(argv[1],"video-same")) {
            short_x(28,7); run(4,6,2);
        } else if (!strcmp(argv[1],"video-diagonal")) {
            run(7,6,3); run(4,6,52); run(28,6,3); run(4,6,52);
            assert(stage()==5); /* 两侧相隔过久 */
            run(28,6,1); run(0,0,1); run(7,6,1); run(4,6,4);
            assert(stage()==5); /* 中央中断 */
            run(4,6,52); run(7,6,1); run(4,6,28); run(28,6,1); run(4,6,2);
        } else if (!strcmp(argv[1],"video-pulse")) {
            run(31,6,1); run(4,6,8);
        } else if (!strcmp(argv[1],"short-ring")) {
            run(28,6,1); run(7,6,1); run(4,6,8);
        } else { run(30, 6, 4); run(15, 6, 4); run(4, 6, 22); run(31, 15, 12); }
        assert(stage() == 6);
        run(4, 6, 34);
        run(21,6,4); assert(stage()==6); run(4,6,8);
        advance_mm(210); run(4,6,2);
        if (!strcmp(argv[1],"video-fast")) short_x(7,28);
        else if (!strcmp(argv[1],"video-same")) short_x(31,4);
        else if (!strcmp(argv[1],"video-diagonal")) {
            run(7,6,1); run(4,6,28);
            assert(stage()==6);
            run(28,6,1);
        } else if (!strcmp(argv[1],"video-pulse")) { run(7,6,1); run(31,6,1); run(28,6,1); }
        else if (!strcmp(argv[1],"short-ring")) { run(7,6,1); run(28,6,1); }
        else { run(15, 6, 4); run(30, 6, 4); }
        if (!strcmp(argv[1],"video-diagonal")) {
            for (i=0;i<28;i++) {
                if (i==0) assert(wheel[0]==SMALL_LOOP_SPEED && wheel[1]==wheel[0]);
                run(i<14 ? 1 : 16, i<14 ? 1 : 8, 1);
                if (i==13) assert(wheel[0]<wheel[1]);
                if (i==27) assert(wheel[0]>wheel[1]);
            }
        }
        run(4, 6, 20);
        if (!strncmp(argv[1],"video-",6)) {
            int speed;
            assert(stage()==7 && !strncmp(ring_label,"R7 RETURN",9));
            if (!strcmp(argv[1],"video-normal")) run(4,6,90);
            if (!strcmp(argv[1],"video-return-bend")) {
                run(4,6,50); run(1,6,35); run(2,6,38);
                assert(wheel[1]-wheel[0]>100 && wheel[0]>0);
                run(6,6,15); assert(wheel[1]-wheel[0]>60);
                run(4,6,60); assert(wheel[0]==wheel[1] && wheel[0]==SMALL_LOOP_SPEED);
            }
            if (!strcmp(argv[1],"video-front-only")) {
                int side;
                for (side=1;side<=16;side*=2) {
                    if (side==4) continue;
                    run(side,0,7);
                    assert(stage()==7 && (side<4 ? wheel[0]<wheel[1] : wheel[0]>wheel[1]));
                    run(4,0,24);
                }
            }
            if (!strcmp(argv[1],"video-exit-edge")) {
                run(4,6,20);
                run(31,6,2);
                assert(stage()==7 && g_car.track.phase!=END_DRIVE);
                run(2,6,14);
                assert(stage()==7 && wheel[0]<wheel[1]);
                run(4,6,20); run(8,6,14);
                assert(stage()==7 && wheel[0]>wheel[1]);
                run(4,6,25);
            }
            advance_mm(150); run(4,6,2);
            speed = (wheel[0]+wheel[1])/2;
            for (i=0;i<10;i++) {
                run(31,6,1);
                assert(wheel[0]>=speed && wheel[0]<=speed+OUTPUT_RAMP_ACCEL+8);
                speed=wheel[0];
            }
            assert(status_title && !strcmp(status_title,"crossing 2"));
            assert(stage()==8 && wheel[0]==speed && wheel[1]==speed);
            for (i=0;i<60;i++) {
                run(28,15,1);
                assert(wheel[0]>=speed && wheel[0]<=speed+OUTPUT_RAMP_ACCEL+8 && wheel[1]==wheel[0]);
                speed=wheel[0];
            }
            assert(speed==SMALL_LOOP_SPEED);
            run(31,15,1);
            assert(g_car.track.state!=RUN_FINISH);
            run(4,6,20);
            assert(!strcmp(status_title,"crossing 2") && !strncmp(ring_label,"END WAIT",8));
            run(2,2,12); assert(wheel[0]<wheel[1]);
            if (!strcmp(argv[1],"video-park-heading")) {
                run(4,2,20); run(31,15,1);
                s_encoder_total[AT8236_CH_FL]+=200;
                s_encoder_total[AT8236_CH_FR]+=200;
                ++total_frame; run(31,15,6);
                assert(wheel[0]>wheel[1] && wheel[0]+wheel[1]==2*BASE_SPEED_ALIGN);
                return 0;
            }
            run(4,6,20); run(7,6,2);
            if (!strcmp(argv[1],"video-finish-between")) {
                unsigned n = (PAIR_COUNTS(FINISH_RUN_MM)+1u)/2u;
                assert(encoder_query_due(g_control_ticks,g_control_ticks-2));
                skip_finish_frame=1;
                run(15,6,1);
                skip_finish_frame=0;
                s_encoder_total[AT8236_CH_FL]+=40;
                s_encoder_total[AT8236_CH_FR]-=40;
                run(30,6,1);
                s_encoder_total[AT8236_CH_FL]+=n-30;
                s_encoder_total[AT8236_CH_FR]-=n-30;
                total_frame++; run(0,0,1);
                assert(wheel[0]>0 && wheel[1]>0);
                s_encoder_total[AT8236_CH_FL]+=10;
                s_encoder_total[AT8236_CH_FR]-=10;
                total_frame++; run(0,0,1);
                assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);
                return 0;
            }
            run(15,6,1);
            assert(g_car.track.phase!=END_DRIVE);
            run(30,6,1);
            if (!strcmp(argv[1],"video-park-left") || !strcmp(argv[1],"video-park-right")) {
                int sign=!strcmp(argv[1],"video-park-left") ? 1 : -1;
                s_encoder_total[AT8236_CH_FL]+=300-sign*40;
                s_encoder_total[AT8236_CH_FR]+=300+sign*40;
                ++total_frame; run(31,15,5);
                assert(sign*(wheel[0]-wheel[1])>0 && wheel[0]+wheel[1]==2*BASE_SPEED_ALIGN);
                s_encoder_total[AT8236_CH_FL]+=150+sign*40;
                s_encoder_total[AT8236_CH_FR]+=150-sign*40;
                ++total_frame; run(0,0,8);
                assert(wheel[0]==wheel[1]);
                return 0;
            }
            if (!strcmp(argv[1],"video-finish-offline")) {
                run(0,0,16);
                assert(!wheel[0] && !wheel[1] && !strcmp(message,"NO ENC"));
                return 0;
            }
            if (!strcmp(argv[1],"video-finish-stale") || !strcmp(argv[1],"video-finish-one-wheel")) {
                assert(g_car.track.phase==END_DRIVE);
                for (i=0;i<75;i++) {
                    total_frame++;
                    if (!strcmp(argv[1],"video-finish-one-wheel")) s_encoder_total[AT8236_CH_FL]+=10;
                    run(0,0,1);
                }
                assert(!wheel[0] && !wheel[1] && !strcmp(message,"NO MOVE"));
                return 0;
            }
            check_finish_distance();
            assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);
            printf("PASS %s speed=%d\n",argv[1],speed); return 0;
        }
        /* 出上环时支线再次扫过右外探头，随后前排全白、中排仍在线。 */
        run(16, 6, 22); run(0, 2, 40);
        assert(!message && stage() == 7 && wheel[0] > 0 && wheel[1] > wheel[0]);
        run(4, 6, 90);
        assert(stage() == 7 && wheel[0] == wheel[1] && wheel[0] == SMALL_LOOP_SPEED);
        if (!strcmp(argv[1],"post-ring-obstacle")) {
            run(2,1,35); /* 前排左内、中排左外：整车带偏差，仍有一致的窄线证据 */
            next_echo=14; run(2,1,7); next_echo=13; run(2,1,1);
            assert(g_car.avoid.state==AVOID_LEFT);
            puts("PASS post-ring-obstacle"); return 0;
        }
        advance_mm(110); run(4,6,2);
        if (!strncmp(argv[1],"return-test-",12)) {
            int gap = !strcmp(argv[1],"return-test-gap");
            int edge = gap ? 4 : atoi(argv[1]+12);
            for (i=0;i<24;i++) {
                int bits = i<18 ? edge : 31;
                run(bits, gap ? 0 : 6, 1);
                if (wheel[0]!=SMALL_LOOP_SPEED || wheel[1]!=SMALL_LOOP_SPEED) {
                    fprintf(stderr,"%s %d ms bits=%d R%u L%d R%d\n",argv[1],10*i,bits,stage(),wheel[0],wheel[1]);
                    return 1;
                }
            }
            assert(stage()==8);
            run(4,6,10); run(31,0,1); check_finish_distance();
            assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);
            printf("PASS %s\n",argv[1]);
            return 0;
        }
        /* 上交点不能误计为下方十字。 */
        assert(g_car.track.state != RUN_FINISH && wheel[0]>0 && wheel[1]>0);
        run(31,15,1);
        assert(wheel[0]==SMALL_LOOP_SPEED && wheel[1]==wheel[0]);
        run(4,6,10); run(31,0,1); check_finish_distance();
        assert(g_car.track.state == RUN_FINISH && !wheel[0] && !wheel[1]);
        run(4,6,90); run(0,0,99); run(2,0,1); run(0,0,100);
        assert(message && !strcmp(message,"END") && !wheel[0] && !wheel[1]);
        s_encoder_total[AT8236_CH_FL] += (20u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q) + 1u;
        run(4,6,2);
        assert(message && !strcmp(message, "END") && !wheel[0] && !wheel[1]);
    } else if (!strcmp(argv[1], "small-ring")) {
        /* 小半径环岛的单圈出圆：窗口按两前轮行程差（=轮距×净转角）开放，
         * 与环岛半径无关。内轮 420 mm、外轮 920 mm 时行程差 500 mm ≈ 3.3 rad，
         * 同一圈就能认出分叉出口。原实现按前左内轮 1225 mm 折算，这种小环
         * 第一圈永远不够，只能再绕一圈，正是"绕两圈才出去"的成因。 */
        run(31, 15, 10); run(4, 6, 90);
        assert(stage() == 1);
        for (i=0; i<3; ++i) { run(6, 2, 10); run(12, 4, 10); }
        assert(stage() == 1);
        run(5, 6, 7); run(4, 6, 8);
        assert(stage() == 3);
        run(1, 2, 40); assert(stage() == 3); /* 先见左外沿，随后才分辨出左支和底线 */
        run(5, 6, 5); assert(stage() == 4); total_frame++;
        /* 入圆后先沿真实单线走够最短进环时间和单线证据。 */
        run(4, 6, 130);
        /* 内轮 300 mm / 外轮 660 mm：行程差 360 mm ≈ 2.4 rad，窗口未开，分叉不生效。 */
        s_encoder_total[AT8236_CH_FL] = 300u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        s_encoder_total[AT8236_CH_FR] = 660u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        total_frame++;
        run(4, 6, 4); run(5, 6, 6);
        assert(stage() == 4);
        /* 内轮 420 mm / 外轮 920 mm：行程差 500 mm，窗口开放，同一圈出圆。 */
        s_encoder_total[AT8236_CH_FL] = 420u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        s_encoder_total[AT8236_CH_FR] = 1320u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        total_frame++; run(4,6,LOWER_EXIT_DELAY_TICKS);
        run(18,1,4);
        assert(stage()==4);
        run(2,1,20); run(18,1,4);
        assert(stage()==5 && !strncmp(ring_label,"RING OUT",8)); /* 中排仍偏左也允许交接。 */
        puts("PASS small-ring");
        return 0;
    } else if (!strcmp(argv[1], "rejoin-hint")) {
        /* 右转回线时里程预算漂移：前排预测横向位置 53 mm，超出 35 mm 的
         * 严格窗口，但仍在两条探头间距内；黑线先压在左侧内探头。
         * 旧的"预算横向位置 ≤35 mm 才认"会把它丢掉，现在先进入 stripe 跟随。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;
        a.encoder_frame=total_frame; a.sign_l=a.sign_r=1;
        a.lateral_mm=100.0f; a.heading_rad=-0.4f;   /* 预算前排在 100+120·sin(-0.4)≈53 mm */
        mid_valid=1; mid_mask=6;
        ++total_frame;
        sensor_select(&s,2);                          /* 黑线落在左侧内探头 */
        assert(avoid_step(&a,100,-1,1,&s,&l,&r));
        /* 斜切时会绕前探头转向：外侧轮向前、内侧轮可短暂反转。 */
        assert(a.state==AVOID_BACK && a.stripe_state && r>0 && l<r);
        puts("PASS rejoin-hint"); return 0;
    } else {
        /* 起点十字、直线摇摆、略过第一处分叉、第二处分叉入圆。 */
        run(31, 15, 10); run(4, 6, 90);
        assert(stage() == 1);
        for (i=0; i<3; ++i) { run(6, 2, 10); run(12, 4, 10); }
        assert(stage() == 1);
        run(5, 6, 7); run(4, 6, 8);
        assert(stage() == 3);
        run(1, 2, 40); assert(stage() == 3); /* 先见左外沿，随后才分辨出左支和底线 */
        run(5, 6, 5); assert(stage() == 4); total_frame++;
        run(4, 6, 100);
        run(16,4,3); assert(!g_car.sensor.lost && g_car.sensor.error==200 && stage()==4);
        run(16,4,30); assert(wheel[0]>wheel[1]);
        run(2, 2, 310);
        inner = wheel[1] - wheel[0];
        run(1, 1, 60);
        assert(inner > 0 && wheel[1] - wheel[0] >= inner && wheel[0] < 0 && wheel[1] > 0);
        run(7, 6, 12); assert(stage() == 4); /* 一簇宽线不会提前出圆 */
        total_frame++; run(4,6,8); run(5,6,8); assert(stage()==4); /* 已见分叉但轮程不足 */
        run(4,6,LOWER_EXIT_DELAY_TICKS); /* 低速参考版的入环保护为3秒。 */
        if (!strcmp(argv[1], "both-wheel-distance")) {
            s_encoder_total[AT8236_CH_FL] += 1600u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
            s_encoder_total[AT8236_CH_FR] += 2410u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        } else if (!strcmp(argv[1], "outer-wheel-route"))
            s_encoder_total[AT8236_CH_FR] -= 2410u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        else s_encoder_total[AT8236_CH_FL] += 1500u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q; total_frame++;
        run(4,6,8); run(20,6,8); run(14,6,8); assert(stage()==4);
        run(16,6,20);
        assert(stage()==4 && g_car.sensor.error==200 && !g_car.sensor.lost && wheel[0]>wheel[1]);
        for (i=0;i<10;i++) {
            run(0,0,1);
            assert(stage()==4 && wheel[0]>wheel[1]);
        }
        run(1,2,30);
        assert(stage()==4 && g_car.sensor.error==-200 && !g_car.sensor.lost && wheel[1]>wheel[0]);
        run(4,6,25);
        if (!strcmp(argv[1],"ring-no-marker")) {
            run(4,6,38);
            assert(stage()==4); /* 车轮未走，即使两排都居中也不能交接。 */
            advance_mm(200); run(4,6,4);
            assert(stage()==4); /* 单轮行程不足以证明直行。 */
            s_encoder_total[AT8236_CH_FR] += 200u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
            total_frame++;
            run(4,6,4);
            assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));
            puts("PASS ring-no-marker");
            return 0;
        }
        run(16,6,4); run(0,6,4); run(14,6,3);
        assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));
        run(18,6,18); run(0,0,4); run(4,6,5); run(18,6,12);
        assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));
        if (!strcmp(argv[1],"rear-fork-straight")) {
            run(4,6,32); run(16,6,8);
            assert(stage()==4 && wheel[1]>wheel[0]);
            run(18,6,8);
            assert(stage()==4);
        }
        run(2,2,20);
        run(!strcmp(argv[1],"outer-wheel-route") ? 22 : 18,6,4);
        assert(stage()==5);
        /* 出口中央、旧圆弧左一/左二、全白交替：不应重新给左转轮差。 */
        assert(ring_label && !strncmp(ring_label,"RING OUT",8));
        if (!strcmp(argv[1],"front-handoff")) {
            run(6,0,170);
            assert(!strncmp(ring_label,"LINE OK",7));
            run(1,2,30);
            assert(wheel[1]>wheel[0] && !message);
            puts("PASS front-handoff");
            return 0;
        }
        run(16,6,4); assert(g_car.sensor.lost && stage()==5);
        run(1,6,4); assert(g_car.sensor.lost && stage()==5);
        for (i=0;i<12;i++) {
            run(2,1,1); /* 两排同时扫到旧左弧，检查实际发送的轮令。 */
            assert(wheel[1]<=wheel[0] && wheel[1]>0);
        }
        run(4,8,12); assert(wheel[1]<=wheel[0]);
        run(2,6,85); /* 保证后续测试覆盖保护结束后的中排航向反馈。 */
        run(4,6,18);
        for (i=0;i<3;i++) {
            run(4,1,3); assert(abs_i16(wheel[0]-wheel[1])<=4);
            run(4,8,3); assert(abs_i16(wheel[0]-wheel[1])<=4);
        }
        run(4,8,10); assert(abs_i16(wheel[0]-wheel[1])>4);
        run(4,6,12);
        /* 切口左弧持续压左二，中排居中；随后前排短白，也应继续接直线。 */
        run(6,6,12); run(2,6,20);
        assert(abs_i16(wheel[0]-wheel[1])<=4);
        run(0,6,22);
        assert(wheel[0]>0 && wheel[1]>0 && !strncmp(ring_label,"RING OUT",8));
        run(0,0,24); run(1,1,10);
        assert(!strncmp(ring_label,"EXIT SEEK",9) && wheel[0]==wheel[1] && wheel[0]>0);
        if (!strcmp(argv[1],"exit-seek-stop")) {
            run(2,1,80);
            assert(message && !strcmp(message,"LOST LINE") && !wheel[0] && !wheel[1]);
            puts("PASS exit-seek-stop");
            return 0;
        }
        run(4,6,6);
        assert(!strncmp(ring_label,"RING OUT",8));
        for (i=0; i<3; ++i) {
            run(2,6,3); run(1,6,3); run(0,6,3);
            assert(stage()==5 && wheel[0]>0 && wheel[1]>0 && abs_i16(wheel[0]-wheel[1])<=4);
            run(4,6,4);
        }
        run(4,6,65); advance_mm(55); run(21,6,30); /* 两端都压线，中央仍按单线直行 */
        assert(stage()==5 && wheel[0]>0 && wheel[1]>0 && abs_i16(wheel[0]-wheel[1])<=4);
        run(4,6,4); advance_mm(SENSOR_ROW_GAP_MM+5); run(4, !strcmp(argv[1],"outer-wheel-route") ? 0 : 6, 90); assert(stage() == 5);
        /* 分叉的第一拍也不能将340的巡航速度直接压成150。 */
        for(i=0;i<8;i++) {
            int l=wheel[0], r=wheel[1];
            run(5,6,1);
            assert(abs_i16(l-wheel[0])<=24 && abs_i16(r-wheel[1])<=24);
        }
        run(21,6,10); run(20,6,8);
        assert(stage()==5 && abs_i16(wheel[0]-wheel[1])<=4);
        assert(ring_label && !strncmp(ring_label,"LINE OK",7));
        advance_mm(10); run(4, 0, 65); /* 仅前排稳定居中也能从低速升至巡航 */
        assert(wheel[0] == CONNECTOR_CRUISE_SPEED && wheel[1] == wheel[0]);
        run(4,0,2); run(4,6,6);
        assert(wheel[0] == CONNECTOR_CRUISE_SPEED && wheel[1] == wheel[0]);
        s_encoder_total[AT8236_CH_FL] += 10000;
        total_frame++; run(4, 6, 25);
        assert(wheel[0] == CONNECTOR_FOLLOW_LIMIT && wheel[1] == wheel[0]);
        run(5,6,5); assert(stage()==5); /* 左侧分簇不能提前进入半速小圈 */
        run(2,6,20); assert(stage()==5 && wheel[1]>wheel[0]);
        run(4,6,20);
        run(28,6,2);
        for (i=0;i<10;i++) {
            int l=wheel[0], r=wheel[1];
            run(i ? 1 : 7, i ? 15 : 6,1);
            assert(abs_i16(l-wheel[0])<=30 && abs_i16(r-wheel[1])<=30);
            assert(abs_i16(wheel[0]-wheel[1])<=abs_i16(l-r));
            /* 过线时允许从上拍轮速逐步收速，不能追随左支线。 */
            if(i>=5) assert(wheel[0]==SMALL_LOOP_SPEED && wheel[1]==wheel[0]); /* 入口仅最左路压到支线，不应被带偏 */
        }
        assert(stage()==6 && wheel[0]==wheel[1]);
        run(2, 6, 11);
        assert(wheel[0] < wheel[1] && wheel[0]+wheel[1]==2*SMALL_LOOP_SPEED); /* 内侧重新接线后才允许转弯 */
        if (!strcmp(argv[1],"tight-cross-exit")) {
            /* 入口后一直在弯上，内轮反转，中间偶尔漏一拍。 */
            for (i=0;i<3;i++) { run(8,6,12); run(0,6,2); }
            assert(stage()==6 && wheel[0]>0 && wheel[1]<wheel[0]);
            advance_mm(210); run(8,6,2); run(7,6,2); run(28,6,4);
            assert(stage()==7);
            puts("PASS tight-cross-exit"); return 0;
        }
        run(4,6,32); assert(stage()==6 && wheel[0]==SMALL_LOOP_SPEED && wheel[1]==wheel[0]);
        run(12,6,10); assert(wheel[0]>wheel[1]);
        run(4,6,2); assert(wheel[0]>wheel[1]);
        run(24,6,6); assert(wheel[0]-wheel[1]>=240);
        run(8,6,10); assert(wheel[0]>wheel[1]);
        run(4,6,4);
        advance_mm(210); run(4,6,2);
        run(7,6,4); run(28,6,4); run(4, 6, 90); assert(stage() == 7);
        advance_mm(110); run(4,6,2);
        if (!strcmp(argv[1],"finish-four")) {
            run(8,4,14); /* 带着右纠偏接近十字 */
            run(27,4,1); /* 中央漏黑，其余四路见黑 */
            assert(message && !strcmp(message,"END RUN") && wheel[0]==wheel[1] && wheel[0]>0);
            run(16,8,5); assert(wheel[0]>wheel[1] && wheel[1]>0);
            run(16,8,8); assert(wheel[0]>wheel[1]);
        } else {
            run(31,6,10);
            assert(wheel[0]==wheel[1] && wheel[0]>0);
            run(30,6,2); run(31,6,2);
            assert(g_car.track.state!=RUN_FINISH);
        }
        run(4,6,90); assert(stage()==8);
        assert(message && !strcmp(message,"END RUN"));
        assert(wheel[0]==wheel[1] && wheel[0]>0);
        run(31,0,1); check_finish_distance();
        assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);
        s_encoder_total[AT8236_CH_FL] += (20u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q) + 1u;
        run(4,6,2);
        assert(message && !strcmp(message, "END") && !wheel[0] && !wheel[1]);
        for (i=0; i<4; ++i) assert(wheel[i] == 0);
    }
    printf("PASS %s\n",argv[1]);
    return 0;
}

void oled_show_encoder_jump(uint32_t a,uint32_t b,uint32_t c,uint32_t d) { (void)a;(void)b;(void)c;(void)d; }

