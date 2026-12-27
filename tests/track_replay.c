/* 桌面回归：模拟GPIO读数和串口输出。控制周期、位图滤波、PID、路线
 * 状态机均来自固件。每个用例单独启动进程，等价于一次上电。 */
#include <assert.h>  /* 引入assert.h中的接口与类型。 */
#include <stdio.h>  /* 引入stdio.h中的接口与类型。 */
#include <stdlib.h>  /* 引入stdlib.h中的接口与类型。 */
#include <string.h>  /* 引入string.h中的接口与类型。 */
#include <math.h>  /* 引入math.h中的接口与类型。 */
#define main firmware_main  /* 定义编译期常量或宏 main。 */
#include "../User/main.c"  /* 引入../User/main.c中的接口与类型。 */
#undef main  /* 指定编译器选项。 */
#define __DMB() ((void)0) /* 桌面回放单线程，按字节模拟中断输入 */
#define CAR_HOST_REPLAY 1  /* 定义编译期常量或宏 CAR_HOST_REPLAY。 */
#include "../User/at8236.c"  /* 引入../User/at8236.c中的接口与类型。 */
#include "../User/bluetooth.c"  /* 引入../User/bluetooth.c中的接口与类型。 */

static uint8_t front_bits, middle_bits;  /* 跨调用保留front_bits、middle_bits。 */
static int16_t wheel[4];  /* 跨调用保留wheel[4]。 */
static const char *message;  /* 跨调用保留message。 */
static char serial_output[256];  /* 跨调用保留serial_output[256]。 */
static unsigned serial_size;  /* 跨调用保留serial_size。 */
static uint8_t capture_serial;  /* 跨调用保留capture_serial。 */
static uint16_t measured_cm;  /* 跨调用保留measured_cm。 */
uint16_t ultrasonic_get_distance_cm(void) { return measured_cm; }  /* 接口用途：取最近的测距结果，单位厘米。 */

uint16_t GPIO_ReadInputData(GPIO_TypeDef *port)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    return port == GPIOA ? front_bits : ((middle_bits ^ 15u) << 12);  /* 返回按条件选择两个候选值之一。 */
}
void GPIO_ResetBits(GPIO_TypeDef *port, uint16_t pins) { (void)port; (void)pins; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
static int16_t next_echo = -1;  /* 计算并保存下一回波。 */
int16_t ultrasonic_poll(uint32_t tick)  /* 接口用途：取出新回波或启动下一次测距。 */
{
    int16_t result = next_echo;  /* 设置result，取值为下一回波。 */
    (void)tick;  /* 显式忽略该值，保留同一调用接口。 */
    next_echo = -1;  /* 计算并保存下一回波。 */
    return result;  /* 返回result。 */
}
FlagStatus USART_GetFlagStatus(USART_TypeDef *port, uint16_t flag)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    assert((port == USART1 || port == USART3) && flag == USART_FLAG_TXE);  /* 校验模拟结果，不满足条件时报告失败。 */
    return SET;  /* 返回SET。 */
}
void USART_SendData(USART_TypeDef *port, uint16_t data)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    static char frame[64];  /* 跨调用保留frame[64]。 */
    static size_t length;  /* 跨调用保留length。 */
    double channel[4];  /* 本句完成前面启动的计算或调用。 */
    int i;  /* 用整数记录当前处理到的下标。 */
    if (port == USART3) {  /* port等于USART3时。 */
        if (capture_serial) {  /* capture_serial非零时。 */
            assert(serial_size + 1u < sizeof serial_output);  /* 校验模拟结果，不满足条件时报告失败。 */
            serial_output[serial_size++] = (char)data;  /* serial_output[serial_size加一。 */
            serial_output[serial_size] = 0;  /* 清零或复位serial_output[serial_size]。 */
        }
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    assert(port == USART1 && length < sizeof(frame)-1);  /* 校验模拟结果，不满足条件时报告失败。 */
    frame[length++] = (char)data;  /* frame[length加一。 */
    if (data != '!') return;  /* 求出判断式，非零才执行分支，结束本次调用，控制权交还调用者。 */
    frame[length] = 0;  /* 清零或复位frame[length]。 */
    assert(sscanf(frame,"$Car:%lf,%lf,%lf,%lf!",channel,channel+1,channel+2,channel+3)==4);  /* 校验模拟结果，不满足条件时报告失败。 */
    for (i=0; i<4; ++i) {  /* 按初值、继续条件和步进依次处理各项。 */
        double speed = -1000.0 * channel[3-i]; /* D,C,B,A = FL,FR,RL,RR */
        wheel[i] = (int16_t)(speed + (speed >= 0 ? 0.5 : -0.5));  /* 按条件选择两个候选值之一，写入wheel[i]。 */
        assert(abs_i16(wheel[i]) <= DRIVER_COMMAND_LIMIT);  /* 校验模拟结果，不满足条件时报告失败。 */
    }
    length = 0;  /* 清零或复位length。 */
}
static const char *ring_label;  /* 跨调用保留ring_label。 */
void oled_show_ring(const char *label) { ring_label=label; }  /* 接口用途：提交当前路线阶段。 */
void oled_show_tuning(int16_t e,int16_t l,int16_t r) { (void)e; (void)l; (void)r; }  /* 接口用途：更新显示 oled_show_tuning。 */
static uint32_t displayed_mm;  /* OLED 最后一次收到的车身中心路程。 */
static uint32_t displayed_ms;  /* 记录终点计时，便于对照发车和最后一拍。 */
void oled_show_result(uint32_t elapsed_ms, uint32_t distance_mm, uint16_t gain_milli)
{
    displayed_ms = elapsed_ms;
    displayed_mm = distance_mm;
    assert(gain_milli==g_car.pace.gain_milli);
    assert(distance_mm == odom_trip_mm(&g_car.odom)); /* 成绩使用双前轮里程。 */
    assert(distance_mm == g_car.track.finish_dist_mm);
}
static const char *status_title;  /* 跨调用保留status_title。 */
void oled_show_status(const char *a,const char *b) { status_title=a; message = b; }  /* 接口用途：提交两行状态文字。 */
void oled_show_avoid_fault(const char *reason, uint32_t stage, uint32_t q,
    uint32_t f, uint32_t b, uint32_t e, int16_t l, int16_t r)  /* 接口用途：更新显示 oled_show_avoid_fault。 */
{
    (void)stage; (void)q; (void)f; (void)b; (void)e; (void)l; (void)r;  /* 显式忽略该值，保留同一调用接口。 */
    message = reason;  /* 设置message，取值为reason。 */
}


/* 不连续喂入有效脉冲的路线测试保持在标定限速。Q8与整数两步截断，
 * 直走目标误差不超过一格，转弯时左右两侧各允许一格舍入。 */
static int at_learning_limit(int value)
{
    return value <= (int)PACE_LEARN_COMMAND && value >= (int)PACE_LEARN_COMMAND-1;
}
/* 低速限幅同时缩小左右命令。把原有的转弯差速门槛按同一比例换算，
 * 正反两侧都检查，不能用放慢整车换取实际转弯半径变大。 */
static int steering_reached(int difference, int required)
{
    return difference > 0 && difference * 256 + 255 >= required * g_car.pace.scale_q8;
}
static int skip_finish_frame;  /* 跨调用保留skip_finish_frame。 */
static void run(int front, int middle, unsigned ticks)  /* 接口用途：调用 run。 */
{
    front_bits = (uint8_t)front;  /* 计算并保存front_bits。 */
    middle_bits = (uint8_t)middle;  /* 计算并保存middle_bits。 */
    while (ticks--) {  /* 条件为真就重复，条件失效后退出循环。 */
        for (unsigned ms=0; ms<CONTROL_PERIOD_MS; ms++) SysTick_Handler();  /* 按初值、继续条件和步进依次处理各项。 */
        if (finish_approach && !skip_finish_frame) total_frame++;  /* 所列条件同时成立时，有效累计帧计数加一。 */
        control_step();  /* 执行一次10毫秒控制，采样后决定轮速。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        assert(wheel[0] == wheel[2] && wheel[1] == wheel[3]); /* 普通轮同侧同速 */
        assert(wheel[0] >= -DRIVER_COMMAND_LIMIT && wheel[0] <= DRIVER_COMMAND_LIMIT);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(wheel[1] >= -DRIVER_COMMAND_LIMIT && wheel[1] <= DRIVER_COMMAND_LIMIT);  /* 校验模拟结果，不满足条件时报告失败。 */
    }
}

/* 控制拍开始和结束都只有中央见黑，交点仅存在于中间的毫秒采样。 */
static void short_x(unsigned first, unsigned second)  /* 接口用途：调用 short_x。 */
{
    for (unsigned ms=0;ms<10;ms++) {  /* 按初值、继续条件和步进依次处理各项。 */
        front_bits = ms>=1 && ms<=3 ? first : ms>=5 && ms<=7 ? second : 4;  /* 设置front_bits，取值为按条件选择两个候选值之一。 */
        SysTick_Handler();  /* 每毫秒采集交叉信号，累计十次通知主循环。 */
    }
    control_step();  /* 执行一次10毫秒控制，采样后决定轮速。 */
}

static unsigned stage(void)  /* 接口用途：调用 stage。 */
{
    return trace_rows[(trace_write + TRACE_ROWS - 1u) % TRACE_ROWS].middle_route >> 4;  /* 返回右移折算到输出量级。 */
}

/* 平面差速回放：12mm宽直线，障碍左缘距线100mm；未实测的右缘沿用150mm。按车身位姿
 * 计算探头是否压线、声束与方块的交点，固件只接收GPIO、回波和编码器。 */
static unsigned obstacle_target = 3, encoder_period = 2;  /* 计算并保存obstacle_target。 */
static void obstacle_course(int gap, int no_exit, int extra_lines)  /* 接口用途：调用 obstacle_course。 */
{
    double x = 0, y = 0, yaw = 0, pulses_l = 0, pulses_r = 0;  /* 计算并保存x。 */
    double follow_until = 0;  /* 清零或复位follow_until。 */
    int tick, j, crossed_gap = 0;  /* 清零或复位crossed_gap。 */
    for (tick = 0; tick < 20000 && (g_car.avoid.completed < obstacle_target || x < follow_until); tick++) {  /* 按初值、继续条件和步进依次处理各项。 */
        double dl = wheel[0] * 0.009, dr = wheel[1] * 0.009;  /* 计算并保存左轮行程增量。 */
        double ds = (dl + dr) / 2, angle = (dr - dl) / AVOID_TRACK_MM;  /* 计算并保存ds。 */
        int front = 0, mid = 0;  /* 计算并保存前排。 */
        unsigned completed = g_car.avoid.completed;  /* 设置completed，取值为g_car.avoid.completed。 */
        x += ds * cos(yaw + angle/2);  /* x累加右侧增量。 */
        y += ds * sin(yaw + angle/2);  /* y累加右侧增量。 */
        yaw += angle;  /* yaw累加右侧增量。 */
        pulses_l += dl * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* 脉冲数左累加右侧增量。 */
        pulses_r += dr * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* 脉冲数右累加右侧增量。 */
        if (tick % (g_car.avoid.state == AVOID_NORMAL ? 10 : encoder_period) == 0) {  /* 检查经过的节拍是否满足时间限制。 */
            s_encoder_total[AT8236_CH_FL] = (int32_t)pulses_l;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
            s_encoder_total[AT8236_CH_FR] = (int32_t)pulses_r;  /* 计算并保存s_encoder_total[AT8236_CH_FR]。 */
            s_encoder_total[AT8236_CH_RL] = (int32_t)pulses_l;  /* 计算并保存s_encoder_total[AT8236_CH_RL]。 */
            s_encoder_total[AT8236_CH_RR] = (int32_t)pulses_r;  /* 计算并保存s_encoder_total[AT8236_CH_RR]。 */
            total_frame++;  /* 有效累计帧计数加一。 */
        }
        for (j=0; j<5; j++)  /* 按初值、继续条件和步进依次处理各项。 */
            if (fabs(y + SENSOR_ROW_GAP_MM*sin(yaw) + (2-j)*15*cos(yaw)) <= 6) front |= 1<<j;  /* 求出判断式，非零才执行分支，前排置位，保留其他位。 */
        for (j=0; j<4; j++)  /* 按初值、继续条件和步进依次处理各项。 */
            if (fabs(y + (1.5-j)*15*cos(yaw)) <= 6) mid |= 1<<j;  /* 求出判断式，非零才执行分支，中排置位，保留其他位。 */
        if (gap && x + SENSOR_ROW_GAP_MM*cos(yaw) >= 215 &&
            (no_exit || x + SENSOR_ROW_GAP_MM*cos(yaw) < 985)) front = 0;  /* 所列条件同时成立时，清零或复位前排。 */
        if (gap && x >= 215 && (no_exit || x < 985)) mid = 0;  /* 所列条件同时成立时，清零或复位中排。 */
        if (extra_lines) {  /* extra_lines非零时。 */
            /* 原线左方55mm铺平行线；回到预计出口附近另放20mm长的短线。
             * 按每只探头的世界坐标读数，横穿和顺行时投影不同。 */
            for (j=0; j<9; ++j) {  /* 按初值、继续条件和步进依次处理各项。 */
                double ahead = j < 5 ? SENSOR_ROW_GAP_MM : 0;  /* 设置ahead，取值为按条件选择两个候选值之一。 */
                double offset = j < 5 ? (2-j)*15 : (1.5-(j-5))*15;  /* 按条件选择两个候选值之一，写入偏移量。 */
                double px = x + ahead*cos(yaw) - offset*sin(yaw);  /* 计算并保存px。 */
                double py = y + ahead*sin(yaw) + offset*cos(yaw);  /* 计算并保存py。 */
                double parallel_y = extra_lines == 2 ? 30 : 55;  /* 设置parallel_y，取值为按条件选择两个候选值之一。 */
                if ((px > 450 && fabs(py-parallel_y) <= 6) ||
                    (extra_lines == 2 && fabs(px - py - 1040) <= 7) ||
                    (px >= 1040 && px <= 1060 && fabs(py) <= 6)) {  /* 所列条件同时成立时。 */
                    if (j < 5) front |= 1<<j;  /* j小于5时，前排置位，保留其他位。 */
                    else mid |= 1<<(j-5);  /* 前面分支未命中，中排置位，保留其他位。 */
                }
            }
        }
        if (tick % 7 == 0) {  /* 检查经过的节拍是否满足时间限制。 */
            int cm;  /* 本句完成前面启动的计算或调用。 */
            next_echo = 0;  /* 清零或复位下一回波。 */
            for (cm=2; cm<=100 && !next_echo; cm++) {  /* 按初值、继续条件和步进依次处理各项。 */
                double sx = x + (5 + cm*10)*cos(yaw), sy = y + (5 + cm*10)*sin(yaw);  /* 计算并保存sx。 */
                for (j=0; j<(int)obstacle_target; j++)  /* 按初值、继续条件和步进依次处理各项。 */
                    if (fabs(sx - (650 + 1100*j)) <= 10 && sy >= -150 && sy <= 100) next_echo = cm;  /* 所列条件同时成立时，设置下一回波，取值为距离厘米数。 */
            }
        }
        for (j=0; j<(int)obstacle_target; j++) {  /* 按初值、继续条件和步进依次处理各项。 */
            /* 底盘用半径85mm圆近似；与方块之间应有足够空间。 */
            double dx = fmax(0, fabs(x-(650 + 1100*j))-10), dy = fmax(0, fmax(y-100,-150-y));  /* 计算并保存dx。 */
            if (dx*dx + dy*dy <= 85*85) fprintf(stderr,"collision x=%.1f y=%.1f yaw=%.2f state=%u\n",x,y,yaw,g_car.avoid.state);  /* 求出判断式，非零才执行分支，调用 fprintf。 */
            assert(dx*dx + dy*dy > 85*85);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        /* 舵机桩不产生扫程。用右侧声束与场景求交生成旁通输入；
         * 100cm表示远处背景的有效反射，无回波由独立用例覆盖。 */
        if ((g_car.avoid.state==AVOID_PARALLEL || g_car.avoid.state==AVOID_BYPASS) && tick%40==0) {  /* 所列条件同时成立时。 */
            int cm,deg,nearest=100;  /* 设置cm,deg,nearest，取值为100。 */
            for (deg=SERVO_SWEEP_LOW_DEG;deg<=SERVO_SWEEP_LOW_DEG+SERVO_SWEEP_STEP_DEG;deg+=10) {  /* 按初值、继续条件和步进依次处理各项。 */
                double ray=yaw+(deg-(int)SERVO_FRONT_DEG)*3.14159265/180;  /* 计算并保存ray。 */
                for (cm=2;cm<nearest;cm++) {  /* 按初值、继续条件和步进依次处理各项。 */
                    double sx=x+5*cos(yaw)+cm*10*cos(ray),sy=y+5*sin(yaw)+cm*10*sin(ray);  /* 计算并保存sx。 */
                    for (j=0;j<(int)obstacle_target;j++)  /* 按初值、继续条件和步进依次处理各项。 */
                        if (fabs(sx-(650+1100*j))<=10 && sy>=-150 && sy<=100) nearest=cm;  /* 所列条件同时成立时，设置最小距离差，取值为距离厘米数。 */
                }
            }
            g_car.avoid.sweep_cycle_min_cm=nearest;  /* 设置g_car.avoid.sweep_cycle_min_cm，取值为最小距离差。 */
            g_car.avoid.sweep_cycle_done=1;  /* 将g_car.avoid.sweep_cycle_done置为1。 */
        }
        {
            int l=wheel[0], r=wheel[1];  /* 计算并保存左。 */
            avoid_state_t prior=g_car.avoid.state;  /* 设置prior，取值为运行阶段。 */
            run(front, mid, 1);  /* 调用 run。 */
            if (g_car.avoid.state == AVOID_BACK) assert(ring_label && !strncmp(ring_label,"S7 BACK",7));
            if (g_car.avoid.state == AVOID_SEEK) assert(ring_label && !strncmp(ring_label,"S9 SEEK",7));
            if (prior == AVOID_BACK && g_car.avoid.state == AVOID_NORMAL)
                assert(ring_label && !strncmp(ring_label,"TRACK",5));
            if (prior==AVOID_BACK && g_car.avoid.state==AVOID_BACK && !gap && !extra_lines &&
                (l || r) && (wheel[0] || wheel[1]) && !g_car.avoid.return_near &&
                g_car.avoid.stripe_state && !g_car.avoid.limit_check && !g_car.avoid.confirm_from_gap) {  /* 所列条件同时成立时。 */
                assert(abs_i16(wheel[0]-l)<=16 && abs_i16(wheel[1]-r)<=16);  /* 校验模拟结果，不满足条件时报告失败。 */
            }
        }
        if (completed != g_car.avoid.completed) {  /* completed不等于g_car.avoid.completed时。 */
            /* 交接看车头。车心和车头相隔 120 mm，车心到达这段线后再核对姿态。 */
            assert(!no_exit && front);
            assert(wheel[0]>0 && wheel[1]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            follow_until = x + 300;
        }
        if (follow_until && x >= follow_until - 50 && x < follow_until) {
            if (g_car.avoid.state!=AVOID_NORMAL || fabs(y)>=25)  /* 任一条件成立时。 */
                fprintf(stderr,"after handoff tick=%d x=%.1f y=%.1f yaw=%.2f state=%u\n",tick,x,y,yaw,g_car.avoid.state);  /* 调用 fprintf。 */
            assert(g_car.avoid.state==AVOID_NORMAL && fabs(y)<25 && cos(yaw)>0.95);
        }
        if (g_car.avoid.state == AVOID_GAP_APPROACH) crossed_gap = 1;  /* 运行阶段等于断线接近时，将crossed_gap置为1。 */
        if (no_exit && g_car.avoid.state == AVOID_FAILED) {  /* 所列条件同时成立时。 */
            assert(crossed_gap && x > 900 && !wheel[0] && !wheel[1] && !g_car.avoid.completed);  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(g_car.avoid.failed_stage == AVOID_SEEK);  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(!strcmp(message,"NO LINE") || (extra_lines && !strcmp(message,"ALIGN LOST")));  /* 校验模拟结果，不满足条件时报告失败。 */
            return;  /* 结束本次调用，控制权交还调用者。 */
        }
        if (message) fprintf(stderr, "tick=%d x=%.1f y=%.1f yaw=%.2f state=%u %s\n",
                             tick,x,y,yaw,g_car.avoid.state,message);  /* message非零时，调用 fprintf。 */
        assert(!message && stage() == 0);  /* 校验模拟结果，不满足条件时报告失败。 */
    }
    printf("completed=%u x=%.0f y=%.0f yaw=%.2f gap_approach=%d\n", g_car.avoid.completed,x,y,yaw,crossed_gap);  /* 调用 printf。 */
    assert(x>=follow_until);  /* 校验模拟结果，不满足条件时报告失败。 */
    assert(!no_exit && (!gap || crossed_gap) && g_car.avoid.completed == obstacle_target && fabs(y) < 25 && cos(yaw) > 0.9);  /* 校验模拟结果，不满足条件时报告失败。 */
}

/* Inject real wheel travel, independent of the number of sensor samples. */
static void advance_mm(unsigned mm)  /* 接口用途：调用 advance_mm。 */
{
    s_encoder_total[AT8236_CH_FL] += mm * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q + 1u;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
    total_frame++;  /* 有效累计帧计数加一。 */
}

static void check_finish_distance(void)  /* 接口用途：调用 check_finish_distance。 */
{
    unsigned pulses = (FINISH_RUN_MM-1u) * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存有效脉冲数。 */
    assert(wheel[0]==BASE_SPEED_ALIGN && wheel[1]==wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
    s_encoder_total[AT8236_CH_FL]+=pulses;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
    s_encoder_total[AT8236_CH_FR]+=pulses;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
    total_frame++; run(0,0,1);  /* 有效累计帧计数加一，调用 run。 */
    assert(wheel[0]==BASE_SPEED_ALIGN && wheel[1]==wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
    pulses = FINISH_RUN_MM * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q + 1u - pulses;  /* 计算并保存有效脉冲数。 */
    s_encoder_total[AT8236_CH_FL]+=pulses;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
    s_encoder_total[AT8236_CH_FR]+=pulses;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
    total_frame++; run(0,0,1);  /* 有效累计帧计数加一，调用 run。 */
    assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
    {
        /* 停车锁存后再收到累计数，既不重算成绩，也不让轮子重启。 */
        uint32_t saved = displayed_mm;
        s_encoder_total[AT8236_CH_FL]+=100;
        s_encoder_total[AT8236_CH_FR]+=100;
        ++total_frame; run(0,0,4);
        assert(displayed_mm==saved && g_car.track.finish_dist_mm==saved && !wheel[0] && !wheel[1]);
    }
}

#ifndef LAP_REPLAY  /* 完整赛道计时仿真复用以上传感器和串口，不重复引入程序入口。 */
/* 按上一拍实际发给 AT8236 的轮令推进编码器。每 100 ms 回一帧，速度响应时间为 80 ms。
 * late 模拟前半段完全没有回包，tilt 每 240 ms 在左右内侧探头之间轻扫 40 ms。 */
static void launch_replay(int tilt, int late, int one_wheel, double gain)
{
    double v[2] = {0}, ticks[2] = {0};
    unsigned t, j, reached = 0;
    int mean = 0;
    for (t = 0; t < 500; ++t) {
        int front = 4, previous = mean;
        for (j = 0; j < 2; ++j) {
            v[j] += (wheel[j] * gain - v[j]) / 9.0;  /* 10 / (80 + 10) 为一阶响应系数。 */
            ticks[j] += v[j] * 0.01 * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        }
        if (t % 10 == 0 && (!late || t >= 310)) {
            s_encoder_total[AT8236_CH_FL] = (int32_t)ticks[0];  /* 左轮正计数。 */
            s_encoder_total[AT8236_CH_FR] = one_wheel ? 0 : -(int32_t)ticks[1];  /* 右轮反计数或受阻。 */
            ++total_frame;
        }
        if (tilt && t % 24 < 4) front = t / 24 % 2 ? 2 : 8;
        if (tilt && t % 96 == 17) front = 0;  /* 两探头间的一拍漏检。 */
        if (t >= 200 && t < 220) front = 31;  /* 第一次下十字。 */
        run(front, 6, 1);
        mean = (wheel[0] + wheel[1]) / 2;
        if (mean >= 220 && !reached) reached = t;
        assert(mean >= 0 && mean <= (int)PACE_MEAN_COMMAND);
        if (t < 190) assert(mean <= previous + (int)PACE_CRUISE_STEP + 1);  /* 保留一格串口取整余量。 */
        if (one_wheel || (late && t < 310)) {
            assert(!g_car.pace.gain_milli && mean <= (int)PACE_LAUNCH_COMMAND);
            if (t == 300) assert(mean >= (int)PACE_FORK_MM_S - 2 && mean <= (int)PACE_FORK_MM_S);
        }
        if (!late && !one_wheel && gain < 0.4 && t >= 185)
            assert(mean >= 215);  /* 快速恢复匀速，十字前后不应突然掉回标定速度。 */
    }
    assert(stage() == 1 && !message);
    if (!tilt && !late && !one_wheel)
        assert(reached && reached - g_car.pace.start_tick + 1u <= 90u);  /* 本模型居中发车后0.9秒内达到220。 */
    if (one_wheel) { assert(g_car.pace.first_gain_ms == 0); return; }
    assert(g_car.pace.first_gain_ms >= (late ? 2600u : 350u));
    assert(g_car.pace.first_gain_ms <= (late ? 3500u : 1100u));
    assert(abs((int)g_car.pace.gain_milli - (int)(gain * 1000)) <= 25);
    if (gain > 0.8) {
        assert(!reached && mean <= (int)(PACE_FORK_MM_S / gain) + 5);  /* 快底盘须遵守路段速度。 */
    } else {
        assert(reached && reached <= (late ? 430u : 170u));
        /* 此时已进入环岛前的分叉准备区，不能用普通直道上限验收。 */
            assert(abs(mean - TRACK_REFERENCE_SPEED) <= 3);
    }
}

int main(int argc, char **argv)  /* 接口用途：运行固件主循环。 */
{
    int inner, before, i;  /* 本句完成前面启动的计算或调用。 */
    assert(argc == 2);  /* 校验模拟结果，不满足条件时报告失败。 */
    pid_init(&g_car.pid);  /* 装入Q8增益并复位控制器。 */
    track_init(&g_car.track);  /* 清除上一次运行记录。 */
    avoid_init(&g_car.avoid);  /* 清空绕障状态并标记距离未知。 */
    /* 下列用例必须从未起步的状态开始，不能先预跑120拍。 */
    if (!strcmp(argv[1],"trip-odometer")) {
        odom_t o;
        uint32_t rev = ENCODER_COUNTS_PER_WHEEL_REV;
        uint32_t circ = WHEEL_CIRCUMFERENCE_MM_Q;
        uint32_t l=0xffffffc0u, r=45u, i;
        odom_reset(&o);
        assert(odom_trip_mm(&o)==ODOM_TRIP_UNKNOWN);
        /* 上电时有旧计数，发车前有人转轮。两者均不应计入这趟。 */
        odom_trip_sample(&o,300u,400u,0,0,0,0);
        odom_trip_sample(&o,l,r,1,-1,0,0);
        assert(odom_trip_mm(&o)==0u);
        /* 前进时两侧编码器符号相反，跨过 32 位边界也应累计一圈。 */
        for (i=0;i<rev;i++) odom_trip_sample(&o,++l,--r,1,-1,1,0);
        assert(odom_trip_mm(&o)==circ && o.distance_mm==0u);
        /* 原地转向、单侧半径为零的转弯、倒车，分别增加 0、半圈、一圈。 */
        l+=rev; r+=rev; odom_trip_sample(&o,l,r,1,-1,1,1);
        assert(odom_trip_mm(&o)==circ);
        l+=rev; odom_trip_sample(&o,l,r,1,-1,1,0);
        assert(odom_trip_mm(&o)==(3u*circ+1u)/2u);
        l-=rev; r+=rev; odom_trip_sample(&o,l,r,1,-1,1,0);
        assert(odom_trip_mm(&o)==(5u*circ+1u)/2u);
        /* 无符号反馈时，匀速原地旋转仍不加路程。跳变后不报虚假总里程。 */
        odom_reset(&o);
        odom_trip_sample(&o,0,0,0,0,0,0);
        odom_trip_sample(&o,rev,rev,0,0,1,1);
        assert(odom_trip_mm(&o)==0u);
        odom_trip_sample(&o,2u*rev,4u*rev,1,1,1,0);
        assert(odom_trip_mm(&o)==2u*circ);
        odom_trip_sample(&o,100u*rev,4u*rev,1,1,1,0);
        assert(odom_trip_mm(&o)==ODOM_TRIP_UNKNOWN);
        return 0;
    }
    if (!strcmp(argv[1],"launch-center")) { launch_replay(0,0,0,.32); return 0; }
    if (!strcmp(argv[1],"launch-trim")) { launch_replay(1,0,0,.32); return 0; }
    if (!strcmp(argv[1],"launch-late")) { launch_replay(1,1,0,.32); return 0; }
    if (!strcmp(argv[1],"launch-stall")) { launch_replay(1,0,1,.32); return 0; }
    if (!strcmp(argv[1],"launch-fast")) { launch_replay(1,0,0,.90); return 0; }
    if (!strcmp(argv[1],"launch-cross")) {
        run(6,6,160);  /* 发车后从未单独压到中央，中央和左二始终同时见黑。 */
        before = (wheel[0] + wheel[1]) / 2;
        assert(before >= (int)PACE_LEARN_COMMAND - 2);
        for (i=0; i<15; ++i) {
            run(31,6,1);  /* 整排突变为全黑时，不能退回起步第一拍。 */
            assert(wheel[0] == wheel[1] && abs(wheel[0] - before) <= 2);
        }
        assert(stage()==1 && !g_car.pace.gain_milli);
        return 0;
    }
    run(4, 6, 120);  /* 调用 run。 */
    if (!strcmp(argv[1],"smooth-yaw")) {
        /* 用最终串口帧检查左右短偏。运动数据有效时，轻微偏航不能把匀速变成急转。 */
        int side, peak[2]={0};
        g_car.pace.gain_milli=320;
        /* 标定已完成且运动反馈有效，先在直线上达到目标，再注入短偏。 */
        for (i=0;i<85;++i) {
            g_car.pace.valid_motion=1;
            g_car.pace.sample_tick=g_control_ticks;
            run(4,6,1);
        }
        assert(abs(wheel[0]+wheel[1]-2*(int)ROAD_CRUISE_COMMAND)<=5);
        for (side=0;side<2;++side) {
            int previous=wheel[1]-wheel[0], sign=side ? -1 : 1;
            for (i=0;i<20;++i) {
                int delta;
                g_car.pace.valid_motion=1;
                g_car.pace.sample_tick=g_control_ticks;
                run(i<4 ? (side ? 8 : 2) : 4,6,1);
                delta=wheel[1]-wheel[0];
                assert(abs(delta-previous)<=(int)(2*STEER_TRIM_STEP+1));
                assert(sign*delta>=0 && abs(wheel[0]+wheel[1]-2*(int)PACE_MEAN_COMMAND)<=5);
                if (abs(delta)>peak[side]) peak[side]=abs(delta);
                previous=delta;
            }
            assert(previous==0 && peak[side]>=12 && peak[side]<=40);
        }
        assert(abs(peak[0]-peak[1])<=2);
        return 0;
    }
    if (!strcmp(argv[1],"s4-open-side")) {
        avoid_t a; sensor_t line={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_PARALLEL; a.encoder_tick=20; a.encoder_frame=total_frame;
        a.heading_rad=a.leg_angle; a.sweep_cycle_min_cm=0;  /* 右方扫到空处，斜边尚未走完。 */
        assert(avoid_step(&a,21,-1,1,&line,&l,&r) && l>0 && r>0 && a.state==AVOID_PARALLEL);
        assert(avoid_step(&a,22,5,1,&line,&l,&r) && !l && !r && a.state==AVOID_FAILED);
        return 0;  /* 近障依旧立即停止。 */
    }
    if (!strcmp(argv[1],"clear-handoff")) {
        g_car.avoid.handoff_guard=1u; g_car.avoid.handoff_tick=g_control_ticks;  /* 复现回线后没有任何正回波。 */
        run(4,6,AVOID_HANDOFF_MS/CONTROL_PERIOD_MS-1u);
        assert(g_car.avoid.handoff_guard);  /* 不可提早跳过保护。 */
        run(4,6,1);
        assert(!g_car.avoid.handoff_guard && wheel[0]>0 && wheel[1]>0);  /* 期满恢复巡航。 */
        return 0;
    }
    if (!strcmp(argv[1],"lower-pulse")) {
        /* 2 ms干扰不能推进路线，3 ms真实横线在主循环采样前已经消失。 */
        for (i=0;i<10;i++) {
            front_bits = (i==3 || i==4) ? 31u : 4u;
            SysTick_Handler();
        }
        control_step(); run(4,6,3);
        assert(stage()==0);
        short_x(31,4); run(4,6,3);
        assert(stage()==1 && wheel[0] && wheel[0]==wheel[1]);
        return 0;
    }
    if (!strcmp(argv[1],"global-black")) {  /* 检查括号内判据的反向结果。 */
        run(31,0,350);  /* 调用 run。 */
        assert(g_car.track.phase==END_WAIT && g_car.track.state!=RUN_FINISH);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(wheel[0]>0 && wheel[1]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        return 0;  /* 返回0。 */
    }
    if (!strcmp(argv[1],"sensor-jump")) {  /* 检查括号内判据的反向结果。 */
        sensor_t front={0};  /* 计算并保存前排。 */
        mid_valid=0;  /* 清零或复位中排线形有效标志。 */
        sensor_select(&front,16); assert(front.error==0);  /* 从当前位图计算线位、偏差和丢线标志，校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&front,1); assert(front.error==0);  /* 从当前位图计算线位、偏差和丢线标志，校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&front,1); assert(front.error==0);  /* 从当前位图计算线位、偏差和丢线标志，校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&front,1); assert(front.error==-200);  /* 从当前位图计算线位、偏差和丢线标志，校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&front,16); sensor_select(&front,0);  /* 从当前位图计算线位、偏差和丢线标志，从当前位图计算线位、偏差和丢线标志。 */
        assert(front.lost && front.error==-200);  /* 校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&front,16); sensor_select(&front,16);  /* 从当前位图计算线位、偏差和丢线标志，从当前位图计算线位、偏差和丢线标志。 */
        assert(front.error==-200);  /* 校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&front,16); assert(front.error==200);  /* 从当前位图计算线位、偏差和丢线标志，校验模拟结果，不满足条件时报告失败。 */
        return 0;  /* 返回0。 */
    }
    if (!strcmp(argv[1],"road-curve")) {  /* 检查括号内判据的反向结果。 */
        for (i=0;i<2;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            int sign=i?-1:1;  /* 计算并保存方向符号。 */
            run(i?16:1,6,30);  /* 调用 run。 */
            run(i?8:2,6,35);  /* 调用 run。 */
            assert(steering_reached(sign*(wheel[1]-wheel[0]),270) && wheel[0]>0 && wheel[1]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(i?12:6,6,18);  /* 调用 run。 */
            assert(steering_reached(sign*(wheel[1]-wheel[0]),180));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,6);  /* 调用 run。 */
            assert(sign*(wheel[1]-wheel[0])>40);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(i?8:2,6,10);  /* 调用 run。 */
            assert(steering_reached(sign*(wheel[1]-wheel[0]),101));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,80);  /* 调用 run。 */
            assert(wheel[0]==wheel[1] && wheel[0]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        return 0;  /* 返回0。 */
    }
    if (!strcmp(argv[1], "timed-turn")) {  /* 检查括号内判据的反向结果。 */
        assert(line_turn_ramp(2,1000)==0);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=1;i<=50;i++)  /* 按初值、继续条件和步进依次处理各项。 */
            assert(line_turn_ramp(1,1000+i)==(i<40 ? i : 40));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(line_turn_ramp(6,1051)==0); /* 左二仍亮，但中央也亮了。 */
        assert(line_turn_ramp(8,1052)==0 && line_turn_ramp(16,1053)==-1);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(line_turn_ramp(2,1054)==0 && line_turn_ramp(2,1055)==1);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(line_turn_ramp(2,1070)==0); /* 避障接管等造成的节拍间隔 */
    } else if (!strcmp(argv[1], "rolling-trim")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为斜行寻线，设置最近有效编码器帧时刻，取值为100。 */
        /* 目标角不变时直行，两侧的角度偏差得到对称修正。 */
        a.leg_angle=AVOID_LEG_MIN_RAD;
        a.signed_feedback=3;
        a.heading_rad=-(a.leg_angle+AVOID_RETURN_EXTRA_RAD);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            (AVOID_BACK_TRIM_MM+5u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        ++total_frame; sensor_select(&s,16);
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && l==r && r>0);
        a.heading_rad-=0.07f;
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && r>l && l>0);
        a.heading_rad+=0.14f;
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && l>r && r>0);
        assert(avoid_step(&a,103,3,1,&s,&l,&r) && !l && !r && a.state==AVOID_FAILED);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "return-extra") || !strcmp(argv[1], "return-unseen")) {  /* 前面分支未命中，任一条件成立时。 */
        avoid_t a; sensor_t s={0};int16_t l,r;unsigned t;  /* 声明a，计算并保存s，声明左、右，声明t。 */
        avoid_init(&a);a.state=AVOID_BACK;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为斜行寻线。 */
        a.progressed=a.encoder_tick=100;a.encoder_frame=total_frame;  /* 计算并保存a.progressed，设置累计编码器帧序号，取值为有效累计帧计数。 */
        a.confirm_from_gap = !strcmp(argv[1], "return-extra");  /* 计算并保存断线上接近障碍标志。 */
        mid_mask=mid_valid=0;  /* 计算并保存中排四路位图。 */
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            (AVOID_SIDE_MM+1u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        for(t=100;t<170;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(a.state==AVOID_BACK && l==AVOID_RETURN_EXTRA_SPEED + AVOID_BACK_SPEED_INCREMENT && r==l);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        assert(avoid_step(&a,170,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        if (a.confirm_from_gap) assert(a.state==AVOID_ALIGN && l==0 && r==0);  /* 断线上接近障碍标志非零时，校验模拟结果，不满足条件时报告失败。 */
        else assert(a.state==AVOID_BACK && l>0 && r>0);  /* 前面分支未命中，校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "curve-rejoin") || !strcmp(argv[1], "front-only-curve")) {  /* 前面分支未命中，任一条件成立时。 */
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned tick;  /* 声明a，计算并保存s，声明左、右，声明节拍编号。 */
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为斜行寻线，设置最近有效编码器帧时刻，取值为100。 */
        a.heading_rad=-0.65f; a.sign_l=a.sign_r=1;  /* 计算并保存相对原道的航向角，计算并保存方向符号左。 */
        sensor_select(&s,4); mid_valid=strcmp(argv[1],"front-only-curve")!=0; mid_mask=mid_valid?6:0;  /* 从当前位图计算线位、偏差和丢线标志。 */
        for (tick=100;tick<155;tick++) {  /* 按初值、继续条件和步进依次处理各项。 */
            ++total_frame;  /* 有效累计帧计数加一。 */
            s_encoder_total[AT8236_CH_FL]+=13;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
            s_encoder_total[AT8236_CH_FR]+=13;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
            if (!avoid_step(&a,tick,-1,1,&s,&l,&r)) break;  /* 按位检查指定信号，依据结果决定是否执行，退出本层循环或选择结构。 */
            assert(a.state==AVOID_BACK && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        assert(tick>101 && a.state==AVOID_NORMAL && a.completed && a.heading_rad < -0.5f);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "limit-line") || !strcmp(argv[1], "limit-right")) {  /* 前面分支未命中，任一条件成立时。 */
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned t;  /* 声明a，计算并保存s，声明左、右，声明t。 */
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为斜行寻线，设置最近有效编码器帧时刻，取值为100。 */
        a.lateral_mm=150; mid_mask=mid_valid=0;  /* 设置相对原道的横向距离，取值为150，计算并保存中排四路位图。 */
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            (AVOID_SIDE_MM+131u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
        ++total_frame; sensor_select(&s,16);  /* 有效累计帧计数加一，从当前位图计算线位、偏差和丢线标志。 */
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.limit_check && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        for(t=101;t<150;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            ++total_frame;  /* 有效累计帧计数加一。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r) && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        if (!strcmp(argv[1],"limit-line")) {  /* 检查括号内判据的反向结果。 */
            sensor_select(&s,4);  /* 从当前位图计算线位、偏差和丢线标志。 */
            for(t=150;t<152;t++) assert(avoid_step(&a,t,-1,1,&s,&l,&r) && l>0 && r>0);  /* 按初值、继续条件和步进依次处理各项。 */
            assert(!avoid_step(&a,152,-1,1,&s,&l,&r) && a.state==AVOID_NORMAL);  /* 校验模拟结果，不满足条件时报告失败。 */
        } else {  /* 前面分支未命中。 */
            for(t=150;t<200;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
                ++total_frame;  /* 有效累计帧计数加一。 */
                s_encoder_total[AT8236_CH_FL]+=3;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]+=3;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
                assert(avoid_step(&a,t,-1,1,&s,&l,&r) && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            }
            for(;t<400 && a.state==AVOID_BACK;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
                ++total_frame;  /* 有效累计帧计数加一。 */
                s_encoder_total[AT8236_CH_FL]+=12;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]+=12;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
                assert(avoid_step(&a,t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
                if (!l && !r) break;  /* 所列条件同时成立时，退出本层循环或选择结构。 */
            }
            assert(!l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
            for(;t<500 && a.state==AVOID_BACK;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
                ++total_frame;  /* 有效累计帧计数加一。 */
                assert(avoid_step(&a,t,-1,1,&s,&l,&r) && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
            }
            assert(a.state==AVOID_FAILED && !strcmp(a.failure,"NO LINE"));  /* 校验模拟结果，不满足条件时报告失败。 */
        }
    } else if (!strcmp(argv[1], "back-no-enc")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_frame=total_frame;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为斜行寻线，设置累计编码器帧序号，取值为有效累计帧计数。 */
        a.encoder_tick=100; mid_valid=0; mid_mask=0;  /* 设置最近有效编码器帧时刻，取值为100，清零或复位中排线形有效标志，清零或复位中排四路位图。 */
        a.pose_l=s_encoder_total[AT8236_CH_FL]; a.pose_r=s_encoder_total[AT8236_CH_FR];  /* 计算并保存a.pose_l，计算并保存a.pose_r。 */
        sensor_select(&s,16);  /* 从当前位图计算线位、偏差和丢线标志。 */
        assert(avoid_step(&a,180,-1,1,&s,&l,&r) && !l && !r && !a.stripe_state);  /* 校验模拟结果，不满足条件时报告失败。 */
        { avoid_t timeout=a;
          assert(avoid_step(&timeout,260,-1,1,&s,&l,&r) && !strcmp(timeout.failure,"NO ENC")); }  /* 校验模拟结果，不满足条件时报告失败。 */
        { unsigned tick; avoid_t center=a;
          sensor_select(&s,4);  /* 从当前位图计算线位、偏差和丢线标志。 */
          for(tick=181;tick<184;tick++)  /* 按初值、继续条件和步进依次处理各项。 */
              assert(avoid_step(&center,tick,-1,1,&s,&l,&r) && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
          sensor_select(&s,31);  /* 从当前位图计算线位、偏差和丢线标志。 */
          assert(avoid_step(&center,188,-1,1,&s,&l,&r) && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
          sensor_select(&s,4);  /* 从当前位图计算线位、偏差和丢线标志。 */
          for(tick=189;tick<192;tick++)  /* 按初值、继续条件和步进依次处理各项。 */
              assert(avoid_step(&center,tick,-1,1,&s,&l,&r) && center.state==AVOID_BACK);  /* 校验模拟结果，不满足条件时报告失败。 */
          assert(!avoid_step(&center,192,-1,1,&s,&l,&r) && center.state==AVOID_NORMAL);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        sensor_select(&s,2);  /* 从当前位图计算线位、偏差和丢线标志。 */
        assert(avoid_step(&a,181,-1,1,&s,&l,&r) && a.stripe_state && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&s,4); mid_valid=1; mid_mask=6;  /* 从当前位图计算线位、偏差和丢线标志，将中排线形有效标志置为1，设置中排四路位图，取值为6。 */
        assert(avoid_step(&a,182,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,183,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,184,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(!avoid_step(&a,185,-1,1,&s,&l,&r) && a.state==AVOID_NORMAL);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "return-crossing")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0};int16_t l,r;unsigned t;  /* 声明a，计算并保存s，声明左、右，声明t。 */
        avoid_init(&a);a.state=AVOID_BACK;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为斜行寻线。 */
        a.progressed=a.encoder_tick=100;a.encoder_frame=total_frame;  /* 计算并保存a.progressed，设置累计编码器帧序号，取值为有效累计帧计数。 */
        a.lateral_mm=280; a.heading_rad=-1.5707963f;a.sign_l=a.sign_r=1;mid_mask=mid_valid=0;  /* 设置相对原道的横向距离，取值为280，计算并保存相对原道的航向角，计算并保存方向符号左，计算并保存中排四路位图。 */
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            145u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.state==AVOID_BACK);  /* 校验模拟结果，不满足条件时报告失败。 */
        /* Near the estimated lane, the right outer/inner pair can appear first. */
        {
            avoid_t trial=a;  /* 设置trial，取值为a。 */
            unsigned right_masks[]={16u,24u,8u};  /* 计算并保存right_masks[]。 */
            trial.lateral_mm=0; trial.heading_rad=0;  /* 清零或复位相对原道的横向距离，清零或复位相对原道的航向角。 */
            for(t=0;t<3;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
                /* A transient previous candidate must not survive right-only contact. */
                trial.stripe_state=1;  /* 将回线候选锁存置为1。 */
                trial.verifying=1;  /* 将trial.verifying置为1。 */
                sensor_select(&s,(uint8_t)right_masks[t]);  /* 从当前位图计算线位、偏差和丢线标志。 */
                assert(avoid_step(&trial,101+t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
                assert(!trial.stripe_state && trial.state==AVOID_BACK && l==r && l>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            }
        }
        for (t=1;t<=31;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            avoid_t trial=a;  /* 设置trial，取值为a。 */
            sensor_select(&s,16u);  /* 从当前位图计算线位、偏差和丢线标志。 */
            assert(avoid_step(&trial,100,-1,1,&s,&l,&r) && !trial.stripe_state && l==r && l>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            sensor_select(&s,(uint8_t)t);  /* 从当前位图计算线位、偏差和丢线标志。 */
            if (t==6u) {  /* 中央和左二同时见线，当拍即可接管。 */
                assert(!avoid_step(&trial,101,-1,1,&s,&l,&r) && trial.completed==1);
                continue;
            }
            if (!(t & 3u)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
                assert(avoid_step(&trial,101,-1,1,&s,&l,&r) && !trial.stripe_state && l==r && l>0);  /* 校验模拟结果，不满足条件时报告失败。 */
                continue;  /* 跳过本轮剩余工作。 */
            }
            assert(avoid_step(&trial,101,-1,1,&s,&l,&r) && trial.stripe_state && r>l);  /* 校验模拟结果，不满足条件时报告失败。 */
            trial.heading_rad=0; trial.lateral_mm=0;  /* 清零或复位相对原道的航向角，清零或复位相对原道的横向距离。 */
            sensor_select(&s,4u);  /* 从当前位图计算线位、偏差和丢线标志。 */
            /* 此时只有中央，先记录。下一拍左一见黑，立即用普通循迹。 */
            assert(avoid_step(&trial,102,-1,1,&s,&l,&r) && trial.back_center_seen);
            sensor_select(&s,1u);
            assert(!avoid_step(&trial,103,-1,1,&s,&l,&r));
            assert(trial.state==AVOID_NORMAL && trial.completed==1 && trial.handoff_guard);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        {
            /* 起始 78 度姿态第一次见线时仍要求基本回正，不能提前交回。 */
            avoid_t strict=a;  /* 设置strict，取值为a。 */
            strict.state=AVOID_BACK; strict.stripe_state=1;  /* 设置运行阶段，取值为斜行寻线，将回线候选锁存置为1。 */
            strict.heading_rad=-0.40f; strict.lateral_mm=15;  /* 计算并保存相对原道的航向角，设置相对原道的横向距离，取值为15。 */
            strict.line_seen_tick=100; strict.encoder_tick=100;  /* 设置黑线已检测标志时刻，取值为100，设置最近有效编码器帧时刻，取值为100。 */
            sensor_select(&s,2u);  /* 从当前位图计算线位、偏差和丢线标志。 */
            assert(avoid_step(&strict,105,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(strict.state==AVOID_BACK && !strict.completed);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
    } else if (!strcmp(argv[1],"verify-at-limit")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a, lost; sensor_t s={0}; int16_t l,r;  /* 声明a、丢线状态，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_SEEK; a.encoder_frame=total_frame;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为接线复核，设置累计编码器帧序号，取值为有效累计帧计数。 */
        a.encoder_tick=a.entered=100;  /* 计算并保存最近有效编码器帧时刻。 */
        a.pose_l=a.pose_r=s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            340u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存a.pose_l。 */
        sensor_select(&s,4);  /* 从当前位图计算线位、偏差和丢线标志。 */
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.rejoin==REJOIN_VERIFY);  /* 校验模拟结果，不满足条件时报告失败。 */
        lost=a;  /* 设置丢线状态，取值为a。 */
        s_encoder_total[AT8236_CH_FL]+=250;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
        s_encoder_total[AT8236_CH_FR]+=250;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&s,0);  /* 从当前位图计算线位、偏差和丢线标志。 */
        assert(avoid_step(&lost,101,-1,1,&s,&l,&r) && !l && !r && lost.state==AVOID_FAILED);  /* 校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&s,4);  /* 从当前位图计算线位、偏差和丢线标志。 */
        s_encoder_total[AT8236_CH_FL]+=320;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
        s_encoder_total[AT8236_CH_FR]+=320;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_NORMAL);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "seek-side-clock")) {
        /* 左二能用于纠偏，不能代替中央确认。持续全白不享受侧路的 400 ms。 */
        avoid_t a, blank; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_SEEK; a.encoder_tick=a.entered=100;
        a.stripe_state=1; a.signed_feedback=3; a.encoder_frame=total_frame;
        sensor_select(&s,4);
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.verifying);
        blank=a;
        sensor_select(&s,0);
        assert(avoid_step(&blank,111,-1,1,&s,&l,&r) && !blank.verifying && !blank.completed && l>0 && r>0);
        sensor_select(&s,2);
        ++total_frame;
        assert(avoid_step(&a,120,-1,1,&s,&l,&r) && l>0 && r>l && !a.completed);
        ++total_frame;
        assert(avoid_step(&a,141,-1,1,&s,&l,&r) && !a.verifying && !a.completed);
    } else if (!strcmp(argv[1], "seek-slits")) {
        /* 接弯时交替压中央、白缝和左二。仅中央可交接，间隙内两轮保持前进。 */
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned t;
        avoid_init(&a); a.state=AVOID_SEEK; a.encoder_tick=a.entered=100;
        a.heading_rad=-0.20f; a.lateral_mm=21; a.stripe_state=1;
        a.signed_feedback=3; a.sign_l=a.sign_r=a.forward_l=a.forward_r=1;
        a.encoder_frame=total_frame;
        for (t=0;t<50;t++) {
            sensor_select(&s,t%5==0 ? 4 : (t%2 ? 0 : 2));
            s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=4*t;
            ++total_frame;
            assert(avoid_step(&a,100+t,-1,1,&s,&l,&r) && l>0 && r>0 && !a.completed);
        }
        sensor_select(&s,4);
        assert(!avoid_step(&a,150,-1,1,&s,&l,&r) && a.completed && a.state==AVOID_NORMAL);
    } else if (!strcmp(argv[1], "seek-bend")) {
        /* 回线时相对旧直线已转过约 16 度，前排居中，车心仍在原道附近。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_SEEK; a.encoder_tick=a.entered=100;
        a.heading_rad=-0.28f; a.lateral_mm=24; a.stripe_state=1;
        a.signed_feedback=3; a.sign_l=a.sign_r=a.forward_l=a.forward_r=1;
        a.encoder_frame=total_frame; sensor_select(&s,4);
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.rejoin==REJOIN_VERIFY);
        assert(l>0 && r>0 && !a.completed);
        sensor_select(&s,0);
        assert(avoid_step(&a,104,-1,1,&s,&l,&r) && l>0 && r>0 && a.verify_blank);
        sensor_select(&s,4);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=100;
        ++total_frame;
        assert(avoid_step(&a,110,-1,1,&s,&l,&r) && !a.verified_mm && !a.completed);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=300;
        ++total_frame;
        assert(!avoid_step(&a,120,-1,1,&s,&l,&r) && a.completed && a.state==AVOID_NORMAL);
    } else if (!strcmp(argv[1], "rejoin-steering")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned t;  /* 声明a，计算并保存s，声明左、右，声明t。 */
        avoid_init(&a);a.state=AVOID_SEEK;a.encoder_frame=total_frame;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为接线复核，设置累计编码器帧序号，取值为有效累计帧计数。 */
        a.progressed=a.encoder_tick=100;  /* 计算并保存a.progressed。 */
        a.start_l=a.pose_l=(uint32_t)s_encoder_total[AT8236_CH_FL];  /* 计算并保存起点左。 */
        a.start_r=a.pose_r=(uint32_t)s_encoder_total[AT8236_CH_FR];  /* 计算并保存起点右。 */
        mid_valid=1;mid_mask=6;mid_error=0;  /* 将中排线形有效标志置为1，设置中排四路位图，取值为6，清零或复位中排横向偏差。 */
        sensor_select(&s,16);  /* 从当前位图计算线位、偏差和丢线标志。 */
        for(t=100;t<110;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(a.state==AVOID_SEEK && l>r && r<0);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        sensor_select(&s,4);  /* 从当前位图计算线位、偏差和丢线标志。 */
        for(t=110;t<117;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(a.state==AVOID_SEEK && l==r && l>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        s_encoder_total[AT8236_CH_FL]+=560;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
        s_encoder_total[AT8236_CH_FR]+=560;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,117,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(a.state==AVOID_NORMAL && a.completed==1);  /* 校验模拟结果，不满足条件时报告失败。 */
        a.state=AVOID_SEEK;a.entered=0;a.rejoin=REJOIN_ALIGN;a.seen_error=-100;  /* 设置运行阶段，取值为接线复核，清零或复位a.entered，设置重新接线子状态，取值为REJOIN_ALIGN，计算并保存已检测标志误差。 */
        a.seen_heading=a.heading_rad;  /* 设置已检测标志航向，取值为相对原道的航向角。 */
        a.centered=0;mid_mask=mid_valid=0;sensor_select(&s,0);  /* 清零或复位居中确认，计算并保存中排四路位图，从当前位图计算线位、偏差和丢线标志。 */
        for(t=118;t<132;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));assert(l+r==0);  /* 校验模拟结果，不满足条件时报告失败，校验模拟结果，不满足条件时报告失败。 */
        }
        assert(avoid_step(&a,132,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,133,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(a.state==AVOID_SEEK && l+r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "rejoin-memory")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l=0,r=0;  /* 声明a，计算并保存s，计算并保存左。 */
        avoid_init(&a); a.state=AVOID_SEEK; a.encoder_tick=100;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为接线复核，设置最近有效编码器帧时刻，取值为100。 */
        mid_valid=1;mid_mask=6;mid_error=0;  /* 将中排线形有效标志置为1，设置中排四路位图，取值为6，清零或复位中排横向偏差。 */
        sensor_select(&s,2);  /* 从当前位图计算线位、偏差和丢线标志。 */
        assert(avoid_step(&a,100,-1,1,&s,&l,&r) && a.rejoin==REJOIN_ALIGN && l<r);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL]-=60;s_encoder_total[AT8236_CH_FR]+=60;  /* s_encoder_total[AT8236_CH_FL]扣除右侧量，s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
        ++total_frame; sensor_select(&s,4);  /* 有效累计帧计数加一，从当前位图计算线位、偏差和丢线标志。 */
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && a.rejoin==REJOIN_VERIFY);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(!a.forward_counts && !a.seen_error);  /* 校验模拟结果，不满足条件时报告失败。 */
        /* 车头继续向左扫过中心，前排和中排落入间隙，须向右回扫。 */
        a.heading_rad+=0.06f;  /* 相对原道的航向角累加右侧增量。 */
        sensor_select(&s,0);mid_valid=mid_mask=0;  /* 从当前位图计算线位、偏差和丢线标志，计算并保存中排线形有效标志。 */
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.rejoin==REJOIN_ALIGN && l>0 && r<0);  /* 校验模拟结果，不满足条件时报告失败。 */
        sensor_select(&s,4);mid_valid=1;mid_mask=6;  /* 从当前位图计算线位、偏差和丢线标志，将中排线形有效标志置为1，设置中排四路位图，取值为6。 */
        assert(avoid_step(&a,103,-1,1,&s,&l,&r) && a.rejoin==REJOIN_VERIFY && !a.completed);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "wall-turn")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l=100,r=100;  /* 声明a，计算并保存s，计算并保存左。 */
        avoid_init(&a);mid_valid=1;mid_mask=6;mid_error=0;s.raw=8;  /* 清空绕障状态并标记距离未知，将中排线形有效标志置为1，设置中排四路位图，取值为6，清零或复位中排横向偏差，设置探头位图，取值为8。 */
        assert(avoid_step(&a,1,2,0,&s,&l,&r) && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,2,2,0,&s,&l,&r) && a.state==AVOID_LEFT);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,24,20,0,&s,&l,&r) && !l && !r);
        ++total_frame;  /* 停稳后收到新累计帧，才允许左转。 */
        assert(avoid_step(&a,25,20,0,&s,&l,&r) && l<0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        avoid_init(&a); a.state=AVOID_INWARD;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为右转回线。 */
        assert(avoid_step(&a,40,5,1,&s,&l,&r) && !l && !r && a.state==AVOID_FAILED);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "avoid-turn-angle")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r; int cm;  /* 声明a，计算并保存s，声明左、右，列出int cm对应的取值。 */
        for (cm=2; cm<=(int)OBSTACLE_STOP_CM; cm++) {  /* 按初值、继续条件和步进依次处理各项。 */
            avoid_init(&a);  /* 清空绕障状态并标记距离未知。 */
            a.state=AVOID_CONFIRM;  /* 设置运行阶段，取值为测距复核。 */
            assert(avoid_step(&a,1,(int16_t)cm,1,&s,&l,&r) && a.state==AVOID_LEFT);  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(a.leg_angle>=AVOID_OUT_MIN_RAD && a.leg_angle<=AVOID_LEG_MAX_RAD);  /* 校验模拟结果，不满足条件时报告失败。 */
            if(cm==(int)OBSTACLE_STOP_CM) assert(a.leg_angle==AVOID_OUT_MIN_RAD);  /* 求出判断式，非零才执行分支，校验模拟结果，不满足条件时报告失败。 */
            if(cm==2) assert(a.leg_angle==AVOID_LEG_MAX_RAD);  /* 距离厘米数等于2时，校验模拟结果，不满足条件时报告失败。 */
        }
    } else if (!strcmp(argv[1], "side-gap-roll")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_BYPASS; a.sweep_cycle_min_cm=0;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为旁通，清零或复位a.sweep_cycle_min_cm。 */
        assert(avoid_step(&a,1,-1,1,&s,&l,&r) && l==AVOID_RETURN_EXTRA_SPEED && r==l);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            AVOID_BYPASS_MM*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+1;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        a.sweep_cycle_done=1;  /* 将a.sweep_cycle_done置为1。 */
        assert(avoid_step(&a,10,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_BYPASS);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,11,-1,1,&s,&l,&r) && a.state==AVOID_BYPASS);  /* 校验模拟结果，不满足条件时报告失败。 */
        a.sweep_cycle_done=1;  /* 将a.sweep_cycle_done置为1。 */
        assert(avoid_step(&a,12,-1,1,&s,&l,&r) && a.state==AVOID_INWARD);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "side-scan-stale")) {
        /* 已走半车长，等到新鲜的侧扫以前不能右转。 */
        avoid_t a; sensor_t s={0}; int16_t l, r;
        avoid_init(&a); a.state=AVOID_BYPASS;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            AVOID_BYPASS_MM*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+1;
        ++total_frame;
        assert(avoid_step(&a,10,-1,1,&s,&l,&r) && !l && !r && !a.clear_scans);
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=-1;
        assert(avoid_step(&a,11,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_BYPASS);
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=0;
        assert(avoid_step(&a,12,-1,1,&s,&l,&r) && a.clear_scans==1);
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=-1;
        assert(avoid_step(&a,13,-1,1,&s,&l,&r) && !a.clear_scans);
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=0;
        assert(avoid_step(&a,14,-1,1,&s,&l,&r) && a.clear_scans==1);
        a.sweep_cycle_done=1;
        assert(avoid_step(&a,15,-1,1,&s,&l,&r) && a.state==AVOID_INWARD);
        /* 行驶时已完成两次净空扫描，到达通过位置不再多等一轮。 */
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=0;
        avoid_init(&a); a.state=AVOID_BYPASS;
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=0;
        assert(avoid_step(&a,16,-1,1,&s,&l,&r) && a.clear_scans==1);
        a.sweep_cycle_done=1;
        assert(avoid_step(&a,17,-1,1,&s,&l,&r) && a.clear_scans==2 && a.state==AVOID_BYPASS);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            AVOID_BYPASS_MM*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+1;
        ++total_frame;
        assert(avoid_step(&a,18,-1,1,&s,&l,&r) && a.state==AVOID_INWARD);
    } else if (!strcmp(argv[1], "bypass-fixed-distance")) {
        /* 净空提前到达不能少走，刚到目标又有近障时也不能多走。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        unsigned target=(AVOID_BYPASS_MM*ENCODER_COUNTS_PER_WHEEL_REV+
                         WHEEL_CIRCUMFERENCE_MM_Q-1u)/WHEEL_CIRCUMFERENCE_MM_Q;
        avoid_init(&a); a.state=AVOID_BYPASS; a.drive_gain=850u;
        a.clear_scans=2;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=target-1u;
        ++total_frame;
        assert(avoid_step(&a,1,-1,1,&s,&l,&r) && l>0 && r>0 && a.state==AVOID_BYPASS);
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=target;
        ++total_frame;
        a.side_cm=14;
        assert(avoid_step(&a,2,-1,1,&s,&l,&r) && !l && !r && !a.clear_scans && a.bypass_reached);
        /* 停稳后少报一个脉冲也不能重新起步。 */
        s_encoder_total[AT8236_CH_FR]=target-1u; ++total_frame;
        a.side_cm=-1; a.sweep_cycle_done=1; a.sweep_cycle_min_cm=0;
        assert(avoid_step(&a,3,-1,1,&s,&l,&r) && !l && !r && a.clear_scans==1);
        a.sweep_cycle_done=1;
        assert(avoid_step(&a,4,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_INWARD);
    } else if (!strcmp(argv[1], "bypass-wait-at-goal")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        unsigned mm;  /* 声明本段轮程毫米数。 */
        avoid_init(&a); a.state=AVOID_BYPASS;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为旁通。 */
        for(mm=1;mm<=AVOID_BYPASS_MM;mm++) {  /* 按初值、继续条件和步进依次处理各项。 */
            unsigned counts=(mm*ENCODER_COUNTS_PER_WHEEL_REV+WHEEL_CIRCUMFERENCE_MM_Q-1u)  /* 计算并保存脉冲数。 */
                            /WHEEL_CIRCUMFERENCE_MM_Q;  /* 本句完成前面启动的计算或调用。 */
            s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=counts;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
            ++total_frame;  /* 有效累计帧计数加一。 */
            assert(avoid_step(&a,100+mm,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
            if(mm<AVOID_BYPASS_MM) assert(a.state==AVOID_BYPASS && l>0 && r>0);  /* 本段轮程毫米数小于AVOID_BYPASS_MM时，校验模拟结果，不满足条件时报告失败。 */
        }
        assert(a.state==AVOID_BYPASS && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=20;  /* 将a.sweep_cycle_done置为1，设置a.sweep_cycle_min_cm，取值为20。 */
        assert(avoid_step(&a,101+mm,-1,1,&s,&l,&r) && a.state==AVOID_BYPASS && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        a.sweep_cycle_done=1; a.sweep_cycle_min_cm=90;  /* 将a.sweep_cycle_done置为1，设置a.sweep_cycle_min_cm，取值为90。 */
        assert(avoid_step(&a,102+mm,-1,1,&s,&l,&r) && a.state==AVOID_BYPASS && a.clear_scans==1);
        assert(avoid_step(&a,103+mm,-1,1,&s,&l,&r) && a.state==AVOID_BYPASS && a.clear_scans==1);
        a.sweep_cycle_done=1;
        assert(avoid_step(&a,104+mm,-1,1,&s,&l,&r) && a.state==AVOID_INWARD && !l && !r);
    } else if (!strcmp(argv[1], "bypass-brake-at-goal")) {
        /* 正前制动和里程到点同拍，前方未复核时不能提前右转。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_BYPASS; a.clear_scans=2;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            AVOID_BYPASS_MM*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+1;
        ++total_frame;
        assert(avoid_step(&a,1,5,1,&s,&l,&r) && !l && !r && a.bypass_reached && a.bypass_braked);
        assert(avoid_step(&a,8,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_BYPASS);
        assert(avoid_step(&a,15,12,1,&s,&l,&r) && !l && !r && a.state==AVOID_INWARD);
    } else if (!strcmp(argv[1], "bypass-echo")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l=0,r=0;  /* 声明a，计算并保存s，计算并保存左。 */
        avoid_init(&a); a.state=AVOID_BYPASS; a.encoder_tick=100;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为旁通，设置最近有效编码器帧时刻，取值为100。 */
        assert(avoid_step(&a,100,10,0,&s,&l,&r) && l>0 && r>0);
        assert(avoid_step(&a,101,5,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,102,-1,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,108,0,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,115,6,0,&s,&l,&r) && l>0 && r>0);
        assert(avoid_step(&a,122,4,0,&s,&l,&r) && !l && !r);
        assert(avoid_step(&a,129,5,0,&s,&l,&r) && !l && !r && a.state==AVOID_BYPASS);
        assert(avoid_step(&a,162,5,0,&s,&l,&r) && !l && !r && a.state==AVOID_FAILED);
    } else if (!strcmp(argv[1], "inner-obstacle")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        run(2,6,40);  /* 调用 run。 */
        next_echo=14;run(2,6,7);  /* 设置下一回波，取值为14，调用 run。 */
        assert(g_car.avoid.state==AVOID_CONFIRM);  /* 校验模拟结果，不满足条件时报告失败。 */
        next_echo=13;run(2,6,1);  /* 设置下一回波，取值为13，调用 run。 */
        assert(g_car.avoid.state==AVOID_LEFT);  /* 校验模拟结果，不满足条件时报告失败。 */
#ifndef REPLAY_SERVO
    } else if (!strcmp(argv[1],"front-recheck")) {
        extern uint8_t replay_front_check, replay_front_block;
        avoid_t a; sensor_t s={0}; int16_t l=125,r=125;
        avoid_init(&a); a.state=AVOID_PARALLEL; a.encoder_tick=100;
        a.entered=100; a.heading_rad=a.leg_angle; a.encoder_frame=total_frame;
        replay_front_check=1;
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_PARALLEL);
        replay_front_check=0; ++total_frame;
        assert(avoid_step(&a,115,-1,1,&s,&l,&r) && l>0 && r>0);
        replay_front_check=1; a.state=AVOID_BYPASS;
        assert(avoid_step(&a,116,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_BYPASS);
        replay_front_block=1; replay_front_check=0;
        assert(avoid_step(&a,123,-1,1,&s,&l,&r) && !l && !r &&
               a.state==AVOID_FAILED && !strcmp(a.failure,"BLOCKED"));
#endif
    } else if (!strcmp(argv[1],"left-query")) {
        g_car.avoid.state=AVOID_LEFT;
        g_car.avoid.encoder_tick=100;
        avoid_command_tick=120;
        encoder_requests=0;
        assert(!encoder_query_due(120,113));  /* 避开本拍刚发的停车命令。 */
        assert(encoder_query_due(121,113));
        ++encoder_requests;
        assert(!encoder_query_due(128,121) && encoder_query_due(132,121));
        ++encoder_requests;
        assert(encoder_query_due(139,132));
    } else if (!strcmp(argv[1],"left-link")) {
        /* S2 起步必须等真实帧。掉帧停止、短断恢复、断线锁停分别验证。 */
        avoid_t a,disconnected; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_LEFT; a.settling=1;
        a.entered=a.encoder_tick=100; a.encoder_frame=total_frame;
        assert(avoid_step(&a,125,-1,1,&s,&l,&r) && !l && !r && a.settling);
        ++total_frame;
        assert(avoid_step(&a,128,-1,1,&s,&l,&r) && l<0 && r>0);
        assert(avoid_step(&a,153,-1,1,&s,&l,&r) && !l && !r);
        disconnected=a;
        assert(avoid_step(&disconnected,528,-1,1,&s,&l,&r) && !l && !r &&
               disconnected.failed_stage==AVOID_LEFT && !strcmp(disconnected.failure,"NO ENC"));
        ++total_frame;
        assert(avoid_step(&a,160,-1,1,&s,&l,&r) && l<0 && r>0);
    } else if (!strcmp(argv[1],"inward-query")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        g_car.avoid.state=AVOID_INWARD;  /* 设置运行阶段，取值为右转回线。 */
        g_car.avoid.encoder_tick=100;  /* 设置最近有效编码器帧时刻，取值为100。 */
        avoid_command_tick=110;  /* 设置避障指令时刻，取值为110。 */
        assert(!encoder_query_due(109,100));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(!encoder_query_due(110,100));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(encoder_query_due(111,100));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(!encoder_query_due(119,111));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(encoder_query_due(120,111));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(!encoder_query_due(126,120));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(encoder_query_due(127,120));  /* 校验模拟结果，不满足条件时报告失败。 */
        avoid_command_tick=140;  /* 设置避障指令时刻，取值为140。 */
        assert(encoder_query_due(140,127));  /* 校验模拟结果，不满足条件时报告失败。 */
        g_car.avoid.encoder_tick=141;  /* 设置最近有效编码器帧时刻，取值为141。 */
        assert(!encoder_query_due(147,140));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(encoder_query_due(150,140));  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1],"inward-resume-back")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_INWARD;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为右转回线。 */
        a.entered=a.encoder_tick=100; a.encoder_frame=total_frame;  /* 计算并保存a.entered，设置累计编码器帧序号，取值为有效累计帧计数。 */
        /* 距当前 S6 目标仍差约 4° 时断帧，补回转角后再切到斜行。 */
        a.leg_angle=AVOID_LEG_MIN_RAD;
        a.heading_rad=-(a.leg_angle+AVOID_RETURN_EXTRA_RAD-0.069813f);
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && l>0 && r<0);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,125,-1,1,&s,&l,&r) && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL]+=100;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
        s_encoder_total[AT8236_CH_FR]-=100;  /* s_encoder_total[AT8236_CH_FR]扣除右侧量。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,155,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(a.state==AVOID_BACK && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1],"inward-retry") || !strcmp(argv[1],"inward-offline")) {  /* 前面分支未命中，任一条件成立时。 */
        avoid_t a; sensor_t s={0}; int16_t l,r; unsigned t;  /* 声明a，计算并保存s，声明左、右，声明t。 */
        avoid_init(&a); a.state=AVOID_INWARD; a.settling=1;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为右转回线，将a.settling置为1。 */
        a.entered=a.encoder_tick=100;  /* 计算并保存a.entered。 */
        a.encoder_frame=total_frame;  /* 设置累计编码器帧序号，取值为有效累计帧计数。 */
        assert(avoid_can_wait_encoder(a.state));  /* 校验模拟结果，不满足条件时报告失败。 */
        for(t=101;t<190;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(a.state==AVOID_INWARD && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        if (!strcmp(argv[1],"inward-offline")) {  /* 检查括号内判据的反向结果。 */
            assert(avoid_step(&a,500,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(a.failed_stage==AVOID_INWARD && !l && !r && !strcmp(a.failure,"NO ENC"));  /* 校验模拟结果，不满足条件时报告失败。 */
        } else {  /* 前面分支未命中。 */
            ++total_frame;  /* 有效累计帧计数加一。 */
            assert(avoid_step(&a,190,-1,1,&s,&l,&r) && l>0 && r<0);  /* 校验模拟结果，不满足条件时报告失败。 */
            for(t=191;t<290;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
                assert(avoid_step(&a,t,-1,1,&s,&l,&r) && a.state==AVOID_INWARD);  /* 校验模拟结果，不满足条件时报告失败。 */
                if(t>=215) assert(!l && !r);  /* t达到或超过215时，校验模拟结果，不满足条件时报告失败。 */
                else assert(l>0 && r<0);  /* 前面分支未命中，校验模拟结果，不满足条件时报告失败。 */
            }
            s_encoder_total[AT8236_CH_FL]+=200;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
            s_encoder_total[AT8236_CH_FR]-=200;  /* s_encoder_total[AT8236_CH_FR]扣除右侧量。 */
            ++total_frame;  /* 有效累计帧计数加一。 */
            assert(avoid_step(&a,290,-1,1,&s,&l,&r) && l>0 && r<0);  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(a.heading_rad < -0.1f && a.state==AVOID_INWARD);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
    } else if (!strcmp(argv[1], "return-wheel")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l=0,r=0; unsigned t;  /* 声明a，计算并保存s，计算并保存左，声明t。 */
        avoid_init(&a); a.state=AVOID_INWARD;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为右转回线。 */
        for (t=1;t<=55;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            ++total_frame;  /* 有效累计帧计数加一。 */
            if (t>21) s_encoder_total[AT8236_CH_FL]+=10;  /* t超过21时，s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        assert(a.state==AVOID_INWARD && l==AVOID_PIVOT_SPEED && r==-AVOID_RETURN_ASSIST);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FR]-=12; ++total_frame;  /* s_encoder_total[AT8236_CH_FR]扣除右侧量，有效累计帧计数加一。 */
        assert(avoid_step(&a,56,-1,1,&s,&l,&r) && r==-AVOID_PIVOT_SPEED);  /* 校验模拟结果，不满足条件时报告失败。 */
        for(t=57;t<=130;t++) {  /* 按初值、继续条件和步进依次处理各项。 */
            ++total_frame;s_encoder_total[AT8236_CH_FL]+=10;  /* 有效累计帧计数加一，s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
            assert(avoid_step(&a,t,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        assert(a.failed_stage==AVOID_INWARD && !strcmp(a.failure,"NO MOVE R") && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "smooth-pivot")) {
        /* 模拟左右两种原地转向。一次新回包把目标从 105 降到 93。
         * 只插入一拍 99。角度已经达到时必须立即停轮，不能再插值。 */
        int sign;
        for (sign=-1; sign<=1; sign+=2) {
            avoid_t a; sensor_t line={0}; int16_t l,r;
            float target=sign>0 ? 1.0f : -(AVOID_LEG_MIN_RAD+AVOID_RETURN_EXTRA_RAD);
            avoid_init(&a);
            a.state=sign>0 ? AVOID_LEFT : AVOID_INWARD;
            a.leg_angle=1.0f;
            a.heading_rad=target-(sign>0 ? 0.345f : -0.321f);
            a.encoder_tick=a.progressed=20;
            a.encoder_frame=total_frame;
            a.signed_feedback=3u;
            a.last_r=sign*AVOID_PIVOT_SPEED;
            a.last_l=-a.last_r;
            assert(avoid_step(&a,21,-1,1,&line,&l,&r) && sign*(r-l)==198 && l+r==0);
            assert(avoid_step(&a,22,-1,1,&line,&l,&r) && sign*(r-l)==186 && l+r==0);
            a.heading_rad=target;
            assert(avoid_step(&a,23,-1,1,&line,&l,&r) && !l && !r);
            assert(a.state==(sign>0 ? AVOID_OFFSET : AVOID_BACK));
        }
    } else if (!strcmp(argv[1], "smooth-offset")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_LEFT; a.heading_rad=a.leg_angle; a.encoder_tick=30;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为左转避障，设置相对原道的航向角，取值为绕障斜行角度。 */
        assert(avoid_step(&a,30,-1,1,&s,&l,&r) && a.state==AVOID_OFFSET);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,35,-1,1,&s,&l,&r) && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,36,-1,1,&s,&l,&r) && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=
            AVOID_OFFSET_MM*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+1;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,46,-1,1,&s,&l,&r) && a.state==AVOID_PARALLEL && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,47,-1,1,&s,&l,&r) && l>0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "s3-start")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_OFFSET; a.encoder_frame=total_frame;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为左侧移出，设置累计编码器帧序号，取值为有效累计帧计数。 */
        a.watched=3; a.mark_l=a.mark_r=0;  /* 设置a.watched，取值为3，计算并保存a.mark_l。 */
        s_encoder_total[AT8236_CH_FR]=10; ++total_frame;  /* 设置s_encoder_total[AT8236_CH_FR]，取值为10，有效累计帧计数加一。 */
        assert(avoid_step(&a,50,-1,1,&s,&l,&r) && l==AVOID_RETURN_ASSIST && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,75,-1,1,&s,&l,&r) && a.state==AVOID_OFFSET && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,76,-1,1,&s,&l,&r) && a.state==AVOID_FAILED &&
               !strcmp(a.failure,"NO MOVE L") && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "s4-feedback") || !strcmp(argv[1], "s5-feedback") ||
               !strcmp(argv[1], "s3-feedback")) {  /* 前面分支未命中，任一条件成立时。 */
        avoid_t a, disconnected; sensor_t s={0}; int16_t l,r;  /* 声明a、disconnected，计算并保存s，声明左、右。 */
        avoid_state_t stage = !strcmp(argv[1],"s3-feedback") ? AVOID_OFFSET :  /* 按条件选择两个候选值之一，写入阶段编号。 */
                              !strcmp(argv[1],"s5-feedback") ? AVOID_BYPASS : AVOID_PARALLEL;  /* 本句完成前面启动的计算或调用。 */
        avoid_init(&a); a.state=stage; a.side_clear=1;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为阶段编号，将侧向离开确认置为1。 */
        a.sweep_cycle_min_cm = stage==AVOID_PARALLEL ? 0 : 20;  /* 设置a.sweep_cycle_min_cm，取值为按条件选择两个候选值之一。 */
        a.heading_rad=0.4f; a.encoder_tick=100; a.encoder_frame=total_frame;  /* 设置相对原道的航向角，取值为0.4f，设置最近有效编码器帧时刻，取值为100，设置累计编码器帧序号，取值为有效累计帧计数。 */
        assert(avoid_step(&a,180,-1,1,&s,&l,&r) && a.state==stage && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        disconnected=a;  /* 设置disconnected，取值为a。 */
        assert(avoid_step(&disconnected,500,-1,1,&s,&l,&r) &&
               disconnected.state==AVOID_FAILED && !strcmp(disconnected.failure,"NO ENC") && !l && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,205,-1,1,&s,&l,&r) && a.state==stage && l>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(stage==AVOID_PARALLEL ? r<0 : r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "left-pivot-lag")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_LEFT; a.leg_angle=1.0f;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为左转避障，设置绕障斜行角度，取值为1.0f。 */
        a.watched=3; a.moved_r=a.encoder_tick=90; a.encoder_frame=total_frame;  /* 设置a.watched，取值为3，计算并保存a.moved_r，设置累计编码器帧序号，取值为有效累计帧计数。 */
        assert(avoid_step(&a,90,-1,1,&s,&l,&r) && l==-AVOID_PIVOT_ASSIST && !r);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && !l && !r && a.state==AVOID_LEFT);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL]-=15; ++total_frame;  /* s_encoder_total[AT8236_CH_FL]扣除右侧量，有效累计帧计数加一。 */
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_LEFT && l<0 && r>0);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "single-obstacle")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        obstacle_target = 1; obstacle_course(0, 0, 0);  /* 将obstacle_target置为1，调用 obstacle_course。 */
    } else if (!strcmp(argv[1], "encoder-jump") || !strcmp(argv[1], "jump-recovery")) {  /* 前面分支未命中，任一条件成立时。 */
        avoid_t a; sensor_t s = {0}; int16_t l=105,r=-105;  /* 声明a，计算并保存s，计算并保存左。 */
        avoid_init(&a); a.state=AVOID_LEFT; a.encoder_frame=total_frame;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为左转避障，设置累计编码器帧序号，取值为有效累计帧计数。 */
        a.start_l=a.start_r=a.pose_l=a.pose_r=100;  /* 计算并保存起点左。 */
        a.encoder_tick=100;  /* 设置最近有效编码器帧时刻，取值为100。 */
        s_encoder_total[AT8236_CH_FL]=50000;  /* 设置s_encoder_total[AT8236_CH_FL]，取值为50000。 */
        s_encoder_total[AT8236_CH_FR]=120;  /* 设置s_encoder_total[AT8236_CH_FR]，取值为120。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        assert(avoid_step(&a,100,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(a.state==AVOID_LEFT && !l && !r && a.pose_l==100);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && a.jump_frames==1);  /* 校验模拟结果，不满足条件时报告失败。 */
        if (!strcmp(argv[1],"jump-recovery")) {  /* 检查括号内判据的反向结果。 */
            s_encoder_total[AT8236_CH_FL]=120;  /* 设置s_encoder_total[AT8236_CH_FL]，取值为120。 */
            ++total_frame;  /* 有效累计帧计数加一。 */
            assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_LEFT && !a.jump_frames);  /* 校验模拟结果，不满足条件时报告失败。 */
            return 0;  /* 返回0。 */
        }
        ++total_frame; assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.state==AVOID_LEFT);  /* 有效累计帧计数加一，校验模拟结果，不满足条件时报告失败。 */
        ++total_frame; assert(avoid_step(&a,103,-1,1,&s,&l,&r));  /* 有效累计帧计数加一，校验模拟结果，不满足条件时报告失败。 */
        assert(a.state==AVOID_FAILED && !strcmp(a.failure,"ENC JUMP"));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(l==0 && r==0 && a.heading_rad==0 && a.lateral_mm==0);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(a.jump_l==50000 && a.jump_r==120 && a.start_l==100);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "obstacle-edge-entry") || !strcmp(argv[1], "obstacle-white-entry")) {  /* 前面分支未命中，任一条件成立时。 */
        int bits = !strcmp(argv[1],"obstacle-edge-entry") ? 16 : 0;  /* 按条件选择两个候选值之一，写入本拍黑线位。 */
        run(4,6,25);  /* 调用 run。 */
        next_echo=15; run(bits,0,1);  /* 设置下一回波，取值为15，调用 run。 */
        assert(g_car.avoid.state==AVOID_CONFIRM);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(bits,0,6); next_echo=15; run(bits,0,1);  /* 调用 run，设置下一回波，取值为15，调用 run。 */
        assert(g_car.avoid.state==AVOID_LEFT);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1],"tx-queue")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        unsigned n;  /* 声明n。 */
        capture_serial=1;  /* 将capture_serial置为1。 */
        bluetooth_send_str("one");  /* 追加串口文字，遇换行才提交整帧。 */
        assert(bluetooth_tx_empty());  /* 校验模拟结果，不满足条件时报告失败。 */
        bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        assert(!bluetooth_tx_empty() && serial_size==0);  /* 校验模拟结果，不满足条件时报告失败。 */
        for(n=0;n<300;n++) bluetooth_send_str("Z");  /* 按初值、继续条件和步进依次处理各项。 */
        bluetooth_send_str("\n");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str("two\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        assert(tx_dropped==1 && !strcmp(serial_output,"one\r\ntwo\r\n"));  /* 校验模拟结果，不满足条件时报告失败。 */
        g_car.max_control_us=987; g_car.missed_ticks=5;  /* 设置最大控制微秒，取值为987，设置g_car.missed_ticks，取值为5。 */
        bluetooth_command("TIMING");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        assert(strstr(serial_output,"MAX_US=987 MISS=5 TX_DROP=1\r\n"));  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "motion-report")) {
        /* 停车和再次启动不应覆盖行车时记录的峰值。 */
        memset(&g_car.motion,0,sizeof g_car.motion);
        g_car.avoid.state=AVOID_PARALLEL;
        record_motion(340,346,4,5);
        record_motion(328,-328,2,5);
        record_motion(0,0,0,5);
        record_motion(900,900,4,5);
        capture_serial=1;
        g_car.pace.first_gain_ms = 810;
        bluetooth_command("MOTION");
        while (!bluetooth_tx_empty()) tx_ready();
        assert(strstr(serial_output," STEP=674 ") && strstr(serial_output," R=5 S=4 F=2 FROM=340,346 TO=328,-328 "));
        assert(g_car.avoid.state==AVOID_PARALLEL && strstr(serial_output," STALE=0 MISS=0 G_MS=810\r\n"));
    } else if (!strcmp(argv[1], "near-limits")) {
        /* 超声波由远到近，物理速度上限必须单调下降。 */
        int cm;
        assert(approach_speed_limit(PACE_APPROACH_CM+10u)==PACE_ROAD_MM_S);
        assert(approach_speed_limit(PACE_APPROACH_CM)==PACE_APPROACH_MM_S);
        assert(approach_speed_limit(OBSTACLE_STOP_CM)==PACE_CONFIRM_MM_S);
        for (cm=60; cm>0; --cm)
            assert(approach_speed_limit(cm-1)<=approach_speed_limit(cm));
    } else if (!strcmp(argv[1], "s4-slew")) {
        /* 由斜行进入回正，右轮应分拍跨过零点，同时保证最终转得动。 */
        avoid_t a; sensor_t s={0}; int16_t l,r,previous=110;
        unsigned t;
        avoid_init(&a); a.state=AVOID_PARALLEL; a.side_clear=1;
        a.heading_rad=1.0f; a.progressed=a.encoder_tick=100; a.encoder_frame=total_frame;
        a.last_l=a.last_r=previous;
        for (t=101;t<=112;t++) {
            a.moved_l=a.moved_r=t;
            assert(avoid_step(&a,t,-1,1,&s,&l,&r) && a.state==AVOID_PARALLEL);
            assert(r>=0 ? (l==r && r<=previous && previous-r<=16) : (l==-r && previous<=0));
            previous=r;
        }
        assert(r<0);
    } else if (!strcmp(argv[1], "s7-right-first")) {
        /* 中央已验证足够距离。右二只出现一拍也必须立即交接。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_BACK; a.stripe_state=a.verifying=1;
        a.signed_feedback=3; a.forward_l=a.forward_r=a.sign_l=a.sign_r=1;
        a.heading_rad=-0.2f; a.lateral_mm=20.0f;
        a.encoder_tick=a.progressed=a.entered=a.line_seen_tick=100;
        a.encoder_frame=total_frame; a.last_l=110; a.last_r=126;
        a.forward_counts=50u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        /* 同时检查主程序。上一拍中央，只有本拍右二，三拍多数仍是中央。 */
        g_car.avoid=a;
        g_car.avoid.encoder_tick=g_car.avoid.entered=g_car.avoid.progressed=
            g_car.avoid.line_seen_tick=g_control_ticks;
        g_car.pace.valid_motion=1; g_car.pace.gain_milli=320;
        g_car.pace.frame=total_frame; g_car.pace.sample_tick=g_control_ticks;
        run(8,0,1);
        assert(g_car.avoid.completed==1 && g_car.avoid.state==AVOID_NORMAL);
        assert(g_car.avoid.handoff_tick==g_control_ticks && wheel[0]>wheel[1] && wheel[1]>0);
        sensor_select(&s,8u);
        assert(!avoid_step(&a,101,-1,1,&s,&l,&r) && a.completed==1);
        assert(a.state==AVOID_NORMAL && a.handoff_tick==101);
    } else if (!strcmp(argv[1], "s7-cancel-bias")) {
        /* 中排无信号。中央单独见线时撤销回正偏置，右二一旦出现就恢复正常右转。 */
        avoid_t *a=&g_car.avoid;
        a->state=AVOID_BACK; a->stripe_state=a->verifying=1;
        a->signed_feedback=3; a->forward_l=a->forward_r=a->sign_l=a->sign_r=1;
        a->heading_rad=-0.14f; a->lateral_mm=18.0f;
        a->encoder_tick=a->progressed=a->entered=a->line_seen_tick=g_control_ticks;
        a->encoder_frame=total_frame;
        a->forward_counts=16u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        g_car.pace.valid_motion=1; g_car.pace.gain_milli=320;
        g_car.pace.frame=total_frame; g_car.pace.sample_tick=g_control_ticks;
        run(4,0,5);
        assert(a->state==AVOID_NORMAL && a->completed==1 && wheel[1]==wheel[0] && wheel[0]>0);
        run(8,0,1);
        assert(a->state==AVOID_NORMAL && wheel[0]>wheel[1] && wheel[1]>0);
        run(8,0,11);
        assert(a->state==AVOID_NORMAL && wheel[0]>wheel[1] && wheel[1]>0);
    } else if (!strcmp(argv[1], "s4-coast")) {
        /* 右轮先因惯性向前80脉冲，再向后80脉冲，车头的净转角应该接近零。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_PARALLEL; a.side_clear=1;
        a.heading_rad=1.0f; a.progressed=a.encoder_tick=100; a.encoder_frame=total_frame;
        a.forward_l=a.forward_r=1; a.sign_l=1; a.sign_r=-1; a.signed_feedback=1;
        s_encoder_total[AT8236_CH_FR]=80; ++total_frame;
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && a.coast_r_mm>0.0f && a.signed_feedback==1);
        s_encoder_total[AT8236_CH_FR]=0; ++total_frame;
        assert(avoid_step(&a,111,-1,1,&s,&l,&r) && a.signed_feedback==3);
        assert(a.coast_r_mm==0.0f && fabsf(a.heading_rad-1.0f)<0.001f);
    } else if (!strcmp(argv[1], "s7-tilted") || !strcmp(argv[1], "s7-tilted-stale") ||
               !strcmp(argv[1], "s7-tilted-no-side")) {
        /* 车身仍斜约 69°，中央出现后有一拍全白。左二出现时就应交还循迹，
         * 与起初有没有扫到右一、轮程是否已经刷新无关。 */
        avoid_t a; sensor_t s={0}; int16_t l, r;
        int fresh = strcmp(argv[1],"s7-tilted-stale") != 0;
        int side = strcmp(argv[1],"s7-tilted-no-side") != 0;
        unsigned j;
        const uint8_t pattern[] = {24, 28, 12, 0, 6, 3};
        avoid_init(&a); a.state=AVOID_BACK; a.heading_rad=-1.20f; a.lateral_mm=149.0f;
        a.signed_feedback=3; a.forward_l=a.forward_r=a.sign_l=a.sign_r=1;
        a.encoder_tick=a.progressed=a.entered=100; a.encoder_frame=total_frame;
        a.pose_l=a.pose_r=1100;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=1100;
        for(j=side?0:1;j<=4;j++) {
            sensor_select(&s,pattern[j]);
            if (j==4 && fresh) ++total_frame;
            if (j==4) {
                assert(!avoid_step(&a,113+j,-1,1,&s,&l,&r) && a.completed==1);
                assert(a.state==AVOID_NORMAL && a.handoff_tick==113+j && !a.back_center_seen);
            } else {
                assert(avoid_step(&a,113+j,-1,1,&s,&l,&r) && !a.completed && a.state==AVOID_BACK);
                assert(a.back_center_seen==(j>=2));
            }
        }
    } else if (!strcmp(argv[1], "s7-thin-sweep")) {
        /* 右侧不能单独交接，中央和左二在同一拍见黑也可以交接。 */
        unsigned i, n;
        for (i=0; i<5; ++i) {
            uint8_t shape[5]={16u,24u,12u,6u,3u};
            avoid_t a; sensor_t s={0}; int16_t l,r;
            avoid_init(&a); a.state=AVOID_BACK;
            a.signed_feedback=3; a.forward_l=a.forward_r=a.sign_l=a.sign_r=1;
            a.heading_rad=-1.20f; a.lateral_mm=149.0f;
            a.encoder_tick=a.progressed=a.entered=100; a.encoder_frame=total_frame;
            mid_valid=mid_mask=0;
            if (i==1) shape[2]=4u;    /* 缺少右二到中央的过渡。 */
            if (i==2) shape[2]=17u;   /* 分离的两条线。 */
            if (i==3) a.confirm_from_gap=1; /* 长断线不能凭一次扫线确认原道。 */
            for (n=0; n<5; ++n) {
                uint32_t pulses=(i==4 || n<2) ? 800u : 1100u;
                s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=pulses;
                sensor_select(&s,shape[n]);
                if (n==3 && i!=3) {
                    assert(!avoid_step(&a,101+n,-1,1,&s,&l,&r));
                    assert(a.completed==1 && a.state==AVOID_NORMAL);
                    break;
                }
                assert(avoid_step(&a,101+n,-1,1,&s,&l,&r) && !a.completed && a.state==AVOID_BACK);
                if (n==2) assert(a.back_center_seen==(i!=2 && i!=3));
            }
        }
    } else if (!strcmp(argv[1], "s7-wide-sweep") || !strcmp(argv[1], "s7-parallel-sweep") ||
               !strcmp(argv[1], "s7-old-sweep") || !strcmp(argv[1], "s7-cross-sweep") ||
               !strcmp(argv[1], "s7-near-sweep") || !strcmp(argv[1], "s7-split-sweep")) {
        /* 单独中央或中间三路连续黑都可置位。两端分开的黑线、全黑不置位。
         * 左一到达时不重新核对是否已回正。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        int near_lane=!strcmp(argv[1],"s7-near-sweep");
        int wide=!strcmp(argv[1],"s7-wide-sweep");
        uint8_t middle=14u;
        if (!strcmp(argv[1],"s7-parallel-sweep")) middle=4u;  /* 单独中央不能证明斜穿。 */
        if (!strcmp(argv[1],"s7-cross-sweep")) middle=31u;  /* 全黑不能拼成斜穿序列。 */
        if (!strcmp(argv[1],"s7-split-sweep")) middle=17u;  /* 两条分开的线也不行。 */
        avoid_init(&a); a.state=AVOID_BACK;
        a.signed_feedback=3; a.forward_l=a.forward_r=a.sign_l=a.sign_r=1;
        a.heading_rad=-1.20f; a.lateral_mm=near_lane ? 145.0f : 149.0f;
        a.encoder_tick=a.progressed=a.entered=100; a.encoder_frame=total_frame;
        a.pose_l=a.pose_r=1100;
        s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=1100;
        mid_mask=mid_valid=0;
        sensor_select(&s,16);
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && !a.stripe_state && a.sweep_line_phase==1u);
        sensor_select(&s,middle);
        assert(avoid_step(&a,102,-1,1,&s,&l,&r) && a.stripe_state==near_lane && !a.completed);
        if (wide) assert(a.sweep_line_phase==2u);
        if (!strcmp(argv[1],"s7-old-sweep")) a.sweep_line_tick=60;  /* 模拟右侧信号已过期。 */
        sensor_select(&s,1);
        if (middle==14u || middle==4u) {
            assert(a.back_center_seen);
            assert(!avoid_step(&a,103,-1,1,&s,&l,&r) && a.completed==1 && a.state==AVOID_NORMAL);
        } else {
            assert(!a.back_center_seen);
            assert(avoid_step(&a,103,-1,1,&s,&l,&r) && !a.completed && a.state==AVOID_BACK);
        }
    } else if (!strcmp(argv[1], "gap-paired")) {
        /* 低速越过一段短白缝，1.8 秒后仍在同一排距内。只给两排一致的窄线放行。
         * 另测左右冲突、旧回包、穿过一排距、宽黑及已经偏出原车道。 */
        unsigned i, n;
        for (i=0; i<7; ++i) {
            avoid_t a; sensor_t s={0}; int16_t l,r;
            uint32_t counts=(i==4 ? 125u : 90u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
            avoid_init(&a); a.state=AVOID_GAP_APPROACH;
            a.encoder_frame=total_frame;
            a.encoder_tick=i==3 ? 180u : 200u;
            a.progressed=a.ahead_tick=200u;
            a.sign_l=a.sign_r=1; a.forward_l=a.forward_r=1;
            a.lateral_mm=i==6 ? 50.0f : 0.0f;
            s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_FR]=counts;
            mid_mask=i==1 || i==2 ? 4u : 2u;
            mid_valid=1; mid_error=mid_mask==4u ? 50 : -50;
            sensor_select(&s,i==1 ? 8u : i==5 ? 31u : 2u);
            for (n=1;n<=3;++n)
                assert(avoid_step(&a,200u+n,30,1,&s,&l,&r) && a.state==AVOID_GAP_APPROACH);
            if (i<2) {
                assert(!avoid_step(&a,204u,30,1,&s,&l,&r));
                assert(a.state==AVOID_NORMAL && a.handoff_guard);
            } else {
                assert(avoid_step(&a,204u,30,1,&s,&l,&r) && a.state==AVOID_GAP_APPROACH);
            }
        }
    } else if (!strcmp(argv[1], "s7-verified")) {
        /* 持续中央见线的直道分支不限制车身角度，仍只累计真实前进的轮程。 */
        unsigned i;
        for (i=0; i<6; ++i) {
            avoid_t a; sensor_t s={0}; int16_t l,r;
            avoid_init(&a); a.state=AVOID_BACK; a.stripe_state=a.verifying=1;
            a.signed_feedback=3; a.forward_l=a.forward_r=a.sign_l=a.sign_r=1;
            a.heading_rad=i==4 ? -0.26f : -0.19f;
            a.lateral_mm=i==2 ? 9.0f : 22.5f;
            a.encoder_tick=a.progressed=a.entered=a.line_seen_tick=100; a.encoder_frame=total_frame;
            a.forward_counts=(i==1 ? 10u : 16u)*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
            a.confirm_from_gap=i==5; mid_valid=mid_mask=0;
            sensor_select(&s,i==3 ? 8u : 4u);
            if (i==0 || i==2 || i==4) assert(!avoid_step(&a,101,-1,1,&s,&l,&r) && a.completed==1 && a.handoff_guard);
            else assert(avoid_step(&a,101,-1,1,&s,&l,&r) && !a.completed && a.state==AVOID_BACK);
        }
    } else if (!strcmp(argv[1], "s7-neighbor")) {
        /* 验证接近原道时的短时记忆。只有中央再次到线才允许提前交接。 */
        const uint8_t masks[] = {0u, 2u, 8u, 16u, 18u, 31u, 0u, 8u, 2u, 8u};
        unsigned i;
        for (i=0; i<sizeof(masks)/sizeof(masks[0]); i++) {
            avoid_t a; sensor_t s={0}; int16_t l,r;
            uint32_t saved=16u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
            avoid_init(&a); a.state=AVOID_BACK; a.stripe_state=a.verifying=1;
            a.signed_feedback=3; a.forward_l=a.forward_r=a.sign_l=a.sign_r=1;
            a.heading_rad=-0.14f; a.lateral_mm=18.0f; a.forward_counts=saved;
            a.encoder_tick=a.progressed=a.entered=a.line_seen_tick=100; a.encoder_frame=total_frame;
            if (i==6) a.line_seen_tick=60; /* 连续空白 410 ms。 */
            if (i==7) a.lateral_mm=AVOID_LANE_MM+1; /* 偏到了相邻车道。 */
            if (i==8) a.encoder_tick=85; /* 160 ms，单次掉包仍保留记录，不能提前交接。 */
            if (i==9) a.encoder_tick=78; /* 230 ms，已超过运动反馈有效期，清除候选。 */
            sensor_select(&s,masks[i]);
            assert(avoid_step(&a,101,-1,1,&s,&l,&r) && !a.completed && a.state==AVOID_BACK);
            assert(!!a.verifying==(i<3 || i==8));
            if (i==8) {
                assert(a.forward_counts==saved);
                sensor_select(&s,4);
                assert(avoid_step(&a,102,-1,1,&s,&l,&r) && !a.completed);
                a.encoder_tick=103; /* 新回包到达，里程证据还在才可以继续。 */
                assert(!avoid_step(&a,103,-1,1,&s,&l,&r) && a.completed);
            }
            if (i<3) {
                assert(a.forward_counts==saved);
                sensor_select(&s,4);
                assert(!avoid_step(&a,102,-1,1,&s,&l,&r) && a.completed==1);
            }
        }
    } else if (!strcmp(argv[1], "s7-early") || !strcmp(argv[1], "s7-gap") ||
               !strcmp(argv[1], "s7-right") || !strcmp(argv[1], "s7-late-frame")) {
        /* 前排中央、双轮前进量、方向与新鲜度要同时可信。中排始终没有信号。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;
        avoid_init(&a); a.state=AVOID_BACK; a.stripe_state=a.verifying=1;
        a.signed_feedback=3; a.forward_l=a.forward_r=a.sign_l=a.sign_r=1;
        a.heading_rad=-0.14f; a.lateral_mm=18.0f;
        a.encoder_tick=a.progressed=a.entered=a.line_seen_tick=100; a.encoder_frame=total_frame;
        mid_mask=mid_valid=0; sensor_select(&s,4);
        a.confirm_from_gap=!strcmp(argv[1],"s7-gap");
        a.forward_counts=14u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        assert(avoid_step(&a,101,-1,1,&s,&l,&r) && a.state==AVOID_BACK);
        a.forward_counts=16u*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        if (!strcmp(argv[1],"s7-right")) sensor_select(&s,8);
        if (!strcmp(argv[1],"s7-late-frame")) a.encoder_tick=85;
        if (!strcmp(argv[1],"s7-early")) {
            assert(!avoid_step(&a,102,-1,1,&s,&l,&r) && a.completed==1 && a.handoff_guard);
        } else {
            assert(avoid_step(&a,102,-1,1,&s,&l,&r) && !a.completed && a.state==AVOID_BACK);
        }
    } else if (!strcmp(argv[1], "serial-gain")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        capture_serial = 1;  /* 将capture_serial置为1。 */
        bluetooth_command("KP=-999999999999999");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        assert(g_car.pid.kp_q8 == -2000 && strstr(serial_output, "KP=-2000 "));  /* 校验模拟结果，不满足条件时报告失败。 */
        bluetooth_command("KP=23x");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        assert(g_car.pid.kp_q8 == -2000 && strstr(serial_output, "ERR"));  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "odom-wrap")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        odom_t odom;  /* 声明odom。 */
        odom_reset(&odom);  /* 重置里程与计时。 */
        odom.enc_last = 0x7fffffffu;  /* 设置odom.enc_last，取值为0x7fffffffu。 */
        odom_update(&odom, (-2147483647 - 1));  /* 把新增编码器脉冲换算为里程。 */
        odom_update(&odom, 2147483647);  /* 把新增编码器脉冲换算为里程。 */
        assert(odom.enc_abs_accum == 2u);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "sonar-monitor")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        before = trace_count;  /* 设置before，取值为轨迹缓存计数。 */
        capture_serial = 1;  /* 将capture_serial置为1。 */
        measured_cm = 103;  /* 设置measured_cm，取值为103。 */
        bluetooth_command("SONAR ON");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        measured_cm = 25;  /* 设置measured_cm，取值为25。 */
        run(4, 6, 100);  /* 调用 run。 */
        assert(!strcmp(serial_output, "CM=103 STATE=0 DONE=0\r\n"
            "CM=25 STATE=0 DONE=0\r\nCM=25 STATE=0 DONE=0\r\n"));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(trace_count == before + 50 && at_learning_limit(wheel[0]));  /* 校验模拟结果，不满足条件时报告失败。 */
        serial_size = 0;  /* 清零或复位serial_size。 */
        bluetooth_command("SONAR OFF");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        bluetooth_command("SONAR");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        run(4, 6, 2);  /* 调用 run。 */
        assert(strstr(serial_output, "SONAR OFF\r\nCM=25 STATE=0 DONE=0\r\n") == serial_output);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(strchr(serial_output, ','));  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "parallel-line") || !strcmp(argv[1], "false-exit") ||
               !strcmp(argv[1], "nearby-false-exit")) {  /* 前面分支未命中，任一条件成立时。 */
        int no_exit = strcmp(argv[1], "parallel-line") != 0;  /* 计算并保存no_exit。 */
        obstacle_course(no_exit, no_exit, !strcmp(argv[1], "nearby-false-exit") ? 2 : 1);  /* 调用 obstacle_course。 */
    } else if (!strcmp(argv[1],"one-obstacle-100ms")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        encoder_period = 100u / CONTROL_PERIOD_MS;  /* 计算并保存encoder_period。 */
        obstacle_target = 1;  /* 将obstacle_target置为1。 */
        obstacle_course(0,0,0);  /* 调用 obstacle_course。 */
    } else if (!strcmp(argv[1], "obstacles") || !strcmp(argv[1], "obstacle-gap") ||
        !strcmp(argv[1], "obstacle-no-exit")) {  /* 前面分支未命中，任一条件成立时。 */
        obstacle_course(strcmp(argv[1], "obstacles") != 0, !strcmp(argv[1], "obstacle-no-exit"), 0);  /* 调用 obstacle_course。 */
    } else if (!strcmp(argv[1], "turn-stall") || !strcmp(argv[1], "turn-release") ||
               !strcmp(argv[1], "arc-stall") || !strcmp(argv[1], "turn-stale")) {  /* 前面分支未命中，任一条件成立时。 */
        int arc = !strcmp(argv[1], "arc-stall");  /* 计算并保存arc。 */
        int release = !strcmp(argv[1], "turn-release");  /* 计算并保存release。 */
        int stale = !strcmp(argv[1], "turn-stale");  /* 计算并保存stale。 */
        int peak = 0, normal_inner;  /* 计算并保存peak。 */
        /* Allow the commanded reversal ramp to settle before measuring baseline. */
        run(arc ? 2 : 1, 6, 90);  /* 调用 run。 */
        normal_inner = abs_i16(wheel[0]);  /* 取绝对值，比较偏差大小时忽略方向，写入normal_inner。 */
        /* 左后卡住，其余三轮正常。使用实车100ms回传周期。 */
        for (i = 0; i < 100; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            if (i % 10 == 0 && !(stale && i >= 40)) {  /* 所列条件同时成立时。 */
                s_encoder_total[AT8236_CH_FR] += 70;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
                s_encoder_total[AT8236_CH_RR] += 70;  /* s_encoder_total[AT8236_CH_RR]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FL] -= 70;  /* s_encoder_total[AT8236_CH_FL]扣除右侧量。 */
                if (release && i >= 50) s_encoder_total[AT8236_CH_RL] -= 70;  /* 所列条件同时成立时，s_encoder_total[AT8236_CH_RL]扣除右侧量。 */
                total_frame++;  /* 有效累计帧计数加一。 */
            }
            run(arc ? 2 : 1, 6, 1);  /* 调用 run。 */
            if (abs_i16(wheel[0]) > peak) peak = abs_i16(wheel[0]);  /* 求出判断式，非零才执行分支，取绝对值，比较偏差大小时忽略方向，写入peak。 */
        }
        /* 急转已达到单轮上限时不能再提速，仍须执行下面的堵转保护。 */
        if (normal_inner == CORNER_WHEEL_LIMIT && !arc) assert(peak == normal_inner);  /* 所列条件同时成立时，校验模拟结果，不满足条件时报告失败。 */
        else assert(peak > normal_inner);  /* 前面分支未命中，校验模拟结果，不满足条件时报告失败。 */
        if (release || stale) {  /* 任一条件成立时。 */
            assert(!message && abs_i16(wheel[0]) == normal_inner);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4, 6, 80);  /* 调用 run。 */
            assert(!message && at_learning_limit(wheel[0]) && at_learning_limit(wheel[1]));  /* 校验模拟结果，不满足条件时报告失败。 */
        } else {  /* 前面分支未命中。 */
            assert(message && !strcmp(message, "STALL B") && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(0, 0, 250);  /* 调用 run。 */
            assert(!strcmp(message, "STALL B") && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
    } else if (!strcmp(argv[1], "turn-inner-gap")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        run(4,6,20); run(1,2,15);  /* 调用 run，调用 run。 */
        for (i=0; i<80; i++) { run(2,2,3); run(0,0,1); }  /* 按初值、继续条件和步进依次处理各项。 */
        run(4,6,40);  /* 调用 run。 */
        assert(!message && wheel[0]>0 && wheel[1]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "staggered-gap")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        next_echo = 45; run(4, 6, 1);  /* 设置下一回波，取值为45，调用 run。 */
        run(0, 6, 7); /* 前排先出线，中排两只内探头仍压住原线 */
        assert(g_car.avoid.state == AVOID_GAP_APPROACH && wheel[0] > 0 && wheel[1] > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i = 0; i < 220 && !message; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            total_frame++; next_echo = OBSTACLE_STOP_CM; run(0, 0, 7);  /* 有效累计帧计数加一，设置下一回波，取值为OBSTACLE_STOP_CM，调用 run。 */
            total_frame++; next_echo = 31; run(0, 0, 7);  /* 有效累计帧计数加一，设置下一回波，取值为31，调用 run。 */
        }
        assert(message && !strcmp(message, "TIMEOUT") && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "pivot-end")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 7); next_echo = OBSTACLE_STOP_CM; run(4, 6, 1);  /* 设置下一回波，取值为OBSTACLE_STOP_CM，调用 run，设置下一回波，取值为OBSTACLE_STOP_CM，调用 run。 */
        for (i = 0; i < 28; i++) { total_frame++; run(0, 0, 1); }  /* 按初值、继续条件和步进依次处理各项。 */
        /* 使用当前几何目标，模拟距离转完还差约 8 mm 的轮缘行程。 */
        { int count=(int)((g_car.avoid.leg_angle*AVOID_TRACK_MM*0.5f-8.0f)
                         *ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q);
          s_encoder_total[AT8236_CH_FL]-=count;  /* s_encoder_total[AT8236_CH_FL]扣除右侧量。 */
          s_encoder_total[AT8236_CH_FR]+=count; }  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
        total_frame++; run(0, 0, 1);  /* 有效累计帧计数加一，调用 run。 */
        assert(wheel[1] == AVOID_PIVOT_SPEED * 4 / 5);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i = 0; i < 30; i++) { total_frame++; run(0, 0, 1); }  /* 按初值、继续条件和步进依次处理各项。 */
        assert(wheel[1] == AVOID_PIVOT_ASSIST);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL] -= 20;  /* s_encoder_total[AT8236_CH_FL]扣除右侧量。 */
        s_encoder_total[AT8236_CH_FR] += 20;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
        total_frame++; run(0, 0, 1);  /* 有效累计帧计数加一，调用 run。 */
        assert(wheel[1] == AVOID_PIVOT_SPEED * 4 / 5);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "pivot-assist")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        next_echo = 31; run(4, 6, 1);  /* 设置下一回波，取值为31，调用 run。 */
        assert(wheel[0] > 0 && g_car.avoid.state == AVOID_NORMAL);  /* 校验模拟结果，不满足条件时报告失败。 */
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 7);  /* 设置下一回波，取值为OBSTACLE_STOP_CM，调用 run。 */
        assert(wheel[0] > 0 && g_car.avoid.state == AVOID_CONFIRM);  /* 校验模拟结果，不满足条件时报告失败。 */
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 1);  /* 设置下一回波，取值为OBSTACLE_STOP_CM，调用 run。 */
        /* 模拟刚离线，板仍回传，但橡胶轮起步较重。 */
        for (i=0; i<52; i++) { total_frame++; run(0, 0, 1); }  /* 按初值、继续条件和步进依次处理各项。 */
        assert(g_car.avoid.state == AVOID_LEFT && wheel[1] == AVOID_PIVOT_ASSIST);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0; i<65; i++) { total_frame++; run(0, 0, 1); }  /* 按初值、继续条件和步进依次处理各项。 */
        assert(!wheel[0] && !wheel[1] && !strcmp(message,"NO MOVE LR"));  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "obstacle-fail")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        next_echo = OBSTACLE_BRAKE_CM; run(4, 6, 1);  /* 设置下一回波，取值为OBSTACLE_BRAKE_CM，调用 run。 */
        assert(wheel[0] == 0 && g_car.avoid.state == AVOID_CONFIRM);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4, 6, 5); assert(g_car.avoid.state == AVOID_CONFIRM);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        next_echo = 0; run(4, 6, 40); assert(wheel[0] > 0 && g_car.avoid.state == AVOID_NORMAL);  /* 清零或复位下一回波，调用 run，校验模拟结果，不满足条件时报告失败。 */
        next_echo = OBSTACLE_STOP_CM; run(4, 6, 7); next_echo = OBSTACLE_STOP_CM; run(0, 0, 130);  /* 设置下一回波，取值为OBSTACLE_STOP_CM，调用 run，设置下一回波，取值为OBSTACLE_STOP_CM，调用 run。 */
        assert(!message && g_car.avoid.state == AVOID_LEFT && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(0,0,280);  /* 调用 run。 */
        assert(message && !strcmp(message, "NO ENC") && g_car.avoid.completed == 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        capture_serial = 1;  /* 将capture_serial置为1。 */
        bluetooth_command("SONAR");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        assert(strstr(serial_output, "STATE=10 DONE=0 AT=2 WHY=NO ENC"));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(wheel[0] == 0 && wheel[1] == 0);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "memory")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        sensor_t front = {0};  /* 计算并保存前排。 */
        const front_record_t *past = 0;  /* 清零或复位past。 */
        uint8_t usable;  /* 声明usable。 */
        int pulses = 0;  /* 清零或复位有效脉冲数。 */
        /* 先向前走，前排由左切换到右；中排在相同里程位置仍应选左线。 */
        for (i = 0; i <= 30; ++i) {  /* 按初值、继续条件和步进依次处理各项。 */
            sensor_select(&front, i < 15 ? 1u : 16u);  /* 从当前位图计算线位、偏差和丢线标志。 */
            s_encoder_total[AT8236_CH_FL] = s_encoder_total[AT8236_CH_FR] = pulses;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
            total_frame++;  /* 有效累计帧计数加一。 */
            g_control_ticks += 10;  /* 累计控制拍数累加右侧增量。 */
            past = front_at_middle(&front, PATH_FORWARD);  /* 按轮程查找中排此时经过的历史线位，写入past。 */
            if (i < 20) assert(!past);  /* i小于20时，校验模拟结果，不满足条件时报告失败。 */
            pulses += 62; /* 每前进约5mm更新一次，模拟有效的累计编码器帧。 */
        }
        assert(past && past->mask == 1 && past->error == -200);  /* 校验模拟结果，不满足条件时报告失败。 */
        mid_mask = 9; mid_valid = 0;  /* 设置中排四路位图，取值为9，清零或复位中排线形有效标志。 */
        assert(estimate_middle(&front, past, &usable) == -150 && usable);  /* 校验模拟结果，不满足条件时报告失败。 */
        /* 旋转中仍收到大约100mm的轮缘行程，但前进里程应冻结；
         * 若把它当成平移，恢复时会错误选到后半段的右线。 */
        for (i = 0; i < 10; ++i) {  /* 按初值、继续条件和步进依次处理各项。 */
            s_encoder_total[AT8236_CH_FL] -= 124;  /* s_encoder_total[AT8236_CH_FL]扣除右侧量。 */
            s_encoder_total[AT8236_CH_FR] += 124;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
            total_frame++;  /* 有效累计帧计数加一。 */
            g_control_ticks += 10;  /* 累计控制拍数累加右侧增量。 */
            assert(!front_at_middle(&front, PATH_TURN));  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 指令已转正，尚无新帧 */
        total_frame++;  /* 有效累计帧计数加一。 */
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 中排两簇：不能确认 */
        mid_mask = 8; mid_valid = 1; mid_error = 150;  /* 设置中排四路位图，取值为8，将中排线形有效标志置为1，设置中排横向偏差，取值为150。 */
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 实测右侧，拒绝旧左线 */
        mid_mask = 1; mid_error = -150;  /* 将中排四路位图置为1，计算并保存中排横向偏差。 */
        past = front_at_middle(&front, PATH_FORWARD);  /* 按轮程查找中排此时经过的历史线位，写入past。 */
        assert(past && past->before_turn && past->error == -200);  /* 校验模拟结果，不满足条件时报告失败。 */
        g_control_ticks += 40;  /* 累计控制拍数累加右侧增量。 */
        assert(!front_at_middle(&front, PATH_FORWARD)); /* 回传中断：旧路段不能继续套用 */
        assert(!front_at_middle(&front, PATH_RESET));  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "turn-memory")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        /* 通过正式控制入口重演：直线、外侧压线、原地转向、前排依次回中。
         * 每100ms回传一次累计编码器，转向时按左右轮各自的符号积分。 */
        int fl = 0, fr = 0;  /* 计算并保存fl。 */
        for (i = 0; i < 450 && !g_car.path_resumed; ++i) {  /* 按初值、继续条件和步进依次处理各项。 */
            int front = i < 280 ? 4 : i < 330 ? 1 : i < 350 ? 2 : 4;  /* 设置前排，取值为按条件选择两个候选值之一。 */
            fl += wheel[0] / 30;  /* fl累加右侧增量。 */
            fr += wheel[1] / 30;  /* fr累加右侧增量。 */
            if (i % 10 == 0) {  /* 求出判断式，非零才执行分支。 */
                s_encoder_total[AT8236_CH_FL] = fl;  /* 设置s_encoder_total[AT8236_CH_FL]，取值为fl。 */
                s_encoder_total[AT8236_CH_FR] = fr;  /* 设置s_encoder_total[AT8236_CH_FR]，取值为fr。 */
                total_frame++;  /* 有效累计帧计数加一。 */
            }
            run(front, 6, 1);  /* 调用 run。 */
            if (i == 279) assert(g_car.path_matches && !g_car.path_resumed);  /* i等于279时，校验模拟结果，不满足条件时报告失败。 */
            if (i == 329) assert(wheel[0] < 0 && wheel[1] > 0 && !g_car.path_resumed);  /* i等于329时，校验模拟结果，不满足条件时报告失败。 */
        }
        assert(g_car.path_resumed && i > 350 && wheel[0] > 0 && wheel[1] > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "driver")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        const char *p = "$motor_4ch_encoder_total:-1,2,-3,4!$MOTOR_4CH_Encoder_20ms:5,6,7,8!";  /* 计算并保存p。 */
        while (*p) encoder_rx_byte(*p++);  /* 条件为真就重复，条件失效后退出循环。 */
        at8236_poll(); at8236_poll();  /* 解析已收齐的驱动板数据帧，解析已收齐的驱动板数据帧。 */
        assert(at8236_encoder_total(2)==-3 && at8236_encoder_20ms(0)==5);  /* 校验模拟结果，不满足条件时报告失败。 */
        p = "$MOTOR_4CH_Encoder_Total: -1, +2, -3, 4 !";  /* 计算并保存p。 */
        while (*p) encoder_rx_byte(*p++);  /* 条件为真就重复，条件失效后退出循环。 */
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
        assert(at8236_encoder_frame() == 2 && at8236_rx_bytes() > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        capture_serial = 1;  /* 将capture_serial置为1。 */
        bluetooth_command("ENC");  /* 处理调试串口 bluetooth_command。 */
        while (!bluetooth_tx_empty()) tx_ready();  /* 条件为真就重复，条件失效后退出循环。 */
        assert(strstr(serial_output, " TOTAL=2 LAST=$MOTOR_4CH_Encoder_Total: -1, +2, -3, 4 !"));  /* 校验模拟结果，不满足条件时报告失败。 */
        p = "$MOTOR_4CH_Encoder_Total:111,2,3!";  /* 计算并保存p。 */
        while (*p) encoder_rx_byte(*p++);  /* 条件为真就重复，条件失效后退出循环。 */
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
        assert(at8236_encoder_total(0)==-1);  /* 校验模拟结果，不满足条件时报告失败。 */
        /* 主循环忙时，运动命令的普通应答不能把唯一的累计帧挤掉。 */
        p = "$MOTOR_4CH_Encoder_Total:10,20,30,40!";  /* 计算并保存p。 */
        while (*p) encoder_rx_byte(*p++);  /* 条件为真就重复，条件失效后退出循环。 */
        for (i=0;i<16;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            p="$OK!"; while (*p) encoder_rx_byte(*p++);  /* 计算并保存p。 */
        }
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
        assert(at8236_encoder_total(0)==10 && at8236_encoder_frame()==3);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0;i<10;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            p="$OK!"; while (*p) encoder_rx_byte(*p++);  /* 计算并保存p。 */
        }
        p="$MOTOR_4CH_Encoder_Total:11,21,31,41!";  /* 计算并保存p。 */
        while (*p) encoder_rx_byte(*p++);  /* 条件为真就重复，条件失效后退出循环。 */
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
        assert(at8236_encoder_total(0)==11 && at8236_encoder_frame()==4);  /* 校验模拟结果，不满足条件时报告失败。 */
        at8236_set_axles(-90,120,DRIVER_COMMAND_LIMIT+45,-DRIVER_COMMAND_LIMIT-25);  /* 按实际通道和安装方向排列四轮命令。 */
        assert(wheel[0]==-90 && wheel[1]==120 && wheel[2]==DRIVER_COMMAND_LIMIT && wheel[3]==-DRIVER_COMMAND_LIMIT);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "pace")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        assert(at_learning_limit(wheel[0]));  /* 校验模拟结果，不满足条件时报告失败。 */
        run(2, 2, 40);  /* 调用 run。 */
        for (i = 0; i < 10; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            run(4, 6, 15);  /* 调用 run。 */
            /* 回正阶段保留差速，检查车身前进量，不将外轮当成车身速度。 */
            assert(wheel[0]>0 && wheel[1]>0 && wheel[0]+wheel[1] <= 2*(int)PACE_LEARN_COMMAND);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(2, 2, 10);  /* 调用 run。 */
        }
        run(4, 6, 80);  /* 调用 run。 */
        assert(at_learning_limit(wheel[0]));  /* 校验模拟结果，不满足条件时报告失败。 */
        run(31, 15, 10); run(4, 6, 100);  /* 调用 run，调用 run。 */
        assert(stage() == 1 && wheel[1] == wheel[0]);
        assert(wheel[0] >= (int)PACE_FORK_MM_S-1 && wheel[0] <= (int)PACE_FORK_MM_S);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "rear")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        assert(at_learning_limit(wheel[0]) && wheel[1] == wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4, 1, 30); /* 前排居中，中排见左线：车头朝左，两侧差速向右回正 */
        assert(wheel[0] > wheel[1] && wheel[1] > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4, 8, 30);  /* 调用 run。 */
        assert(wheel[0] < wheel[1] && wheel[0] > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(2, 8, 30); /* 左内探头持续压线：前排决定向左跟弧 */
        assert(wheel[0] < wheel[1] && wheel[0] > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4, 6, 60);  /* 调用 run。 */
        assert(at_learning_limit(wheel[0]) && wheel[1] == wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "loss")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        run(2, 2, 20);  /* 调用 run。 */
        run(0, 0, 12);  /* 调用 run。 */
        run(8, 4, 40);  /* 调用 run。 */
        assert(!message && wheel[0] > wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(0, 0, 230);  /* 调用 run。 */
        assert(message && !strcmp(message, "LOST LINE"));  /* 校验模拟结果，不满足条件时报告失败。 */
        before = trace_write;  /* 设置before，取值为轨迹缓存写位置。 */
        run(0, 0, 900);  /* 调用 run。 */
        assert(before == trace_write);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0; i<4; ++i) assert(wheel[i] == 0);  /* 按初值、继续条件和步进依次处理各项。 */
    } else if (!strcmp(argv[1], "center")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        /* 左外→左内不能放行；中央闪一下也不能放行。左右镜像复测。 */
        int side;  /* 本句完成前面启动的计算或调用。 */
        for (side = -1; side <= 1; side += 2) {  /* 按初值、继续条件和步进依次处理各项。 */
            int edge = side < 0 ? 1 : 16;  /* 设置edge，取值为按条件选择两个候选值之一。 */
            int near = side < 0 ? 2 : 8;  /* 设置近障，取值为按条件选择两个候选值之一。 */
            run(edge, 6, 90);  /* 调用 run。 */
            assert(wheel[0] * side > 0 && wheel[1] * side < 0);  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(wheel[0] + wheel[1] == 0);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(near, 6, 26);  /* 调用 run。 */
            assert(wheel[0]>0 && wheel[1]>0 && (wheel[0]-wheel[1])*side>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4, 6, 2); run(near, 6, 15);  /* 调用 run，调用 run。 */
            assert(wheel[0]>0 && wheel[1]>0 && (wheel[0]-wheel[1])*side>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4, 6, 100);  /* 调用 run。 */
            assert(!message && wheel[0] == wheel[1] && wheel[0] > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
    } else if (!strncmp(argv[1],"video-",6) || !strcmp(argv[1],"instant-cross") || !strncmp(argv[1],"return-test-",12) || !strcmp(argv[1], "junctions") || !strcmp(argv[1], "short-ring") ||
               !strcmp(argv[1], "post-ring-obstacle")) {  /* 前面分支未命中，任一条件成立时。 */
        run(15, 6, 12); run(4, 6, 30);  /* 调用 run，调用 run。 */
        assert(stage() == 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        if (!strcmp(argv[1],"instant-cross")) {  /* 检查括号内判据的反向结果。 */
            int speed = (wheel[0]+wheel[1])/2;  /* 计算并保存前进速度目标。 */
            run(31,0,1);  /* 调用 run。 */
            for (i=0;i<16;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                assert(wheel[0]==speed && wheel[1]==speed && speed>0);  /* 校验模拟结果，不满足条件时报告失败。 */
                run(4,6,1);  /* 调用 run。 */
            }
            run(4,6,74);  /* 调用 run。 */
        } else {  /* 前面分支未命中。 */
            /* 斜穿时保留横扫判断。 */
            run(15, 6, 3); run(14, 6, 1); run(30, 6, 3); run(4, 6, 90);  /* 调用 run，调用 run，调用 run，调用 run。 */
        }
        assert(stage() == 1);  /* 校验模拟结果，不满足条件时报告失败。 */
        if (!strcmp(argv[1],"video-fork-stale")) {
            /* 同一处分叉被白缝分成两段时，重复的编码器读数不能让 R2 提前解锁。 */
            total_frame++; run(4,6,8);
            s_encoder_total[AT8236_CH_FL] += 50;
            s_encoder_total[AT8236_CH_FR] += 50;
            total_frame++; run(5,6,7);
            assert(g_car.pace.valid_motion && stage()==2);
            total_frame++; run(4,6,7); run(5,6,6);
            assert(!g_car.pace.valid_motion && stage()==2);
            /* 恢复实测行程后，正常的第二分叉仍然可以进入环岛。 */
            for (i=0; i<14; ++i) {
                unsigned dx = 10u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
                s_encoder_total[AT8236_CH_FL] += dx;
                s_encoder_total[AT8236_CH_FR] += dx;
                total_frame++; run(4,6,10);
            }
            run(5,6,8);
            assert(stage()==4 && !message);
            return 0;
        }
        if (!strcmp(argv[1],"video-fork-ramp")) {
            /* 第一处分叉前已限到155。左一和中央同时见线时，每拍只降一小步。
             * 未接编码器的回放也要平滑，仍由原来的多数投票决定什么时候进下一段。 */
            int previous = wheel[0];
            for (i=0; i<3; ++i) {
                run(5,6,1);
                assert(wheel[0] == wheel[1] && wheel[0] < previous && previous-wheel[0] <= 14);
                previous = wheel[0];
            }
            assert(previous >= (int)PACE_ENTRY_MM_S-1 && previous <= (int)PACE_ENTRY_MM_S);
            run(5,6,4);  /* 补足7拍，只改变观察方式。 */
        } else run(5,6,7);
        run(4,6,8); run(5,6,10);
        assert(stage() == 4);
        /* 在入圆保护时间内已走过清晰单线。随后单线之间夹有宽线，
         * 若要求3秒后再连续清晰300ms，本圈出口会一直不开放。 */
        run(4, 6, 180);  /* 调用 run。 */
        for (i=0; i<24; ++i) { run(2, 2, 7); run(7, 6, 4); }  /* 按初值、继续条件和步进依次处理各项。 */
        assert(stage() == 4);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(!strncmp(ring_label,"RING ARM",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        run(5,0,4); /* 左一＋中央，和入环相同；中排空白，轮程未更新。 */
        assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        advance_mm(SENSOR_ROW_GAP_MM/2u+1u); run(4,6,20);
        if (!strcmp(argv[1],"video-fork-ramp") || !strcmp(argv[1],"video-fork-noise")) {
            int delta;
            run(2,2,30);  /* 越过后方干扰线，在左弧上接近真正的切点。 */
            if (!strcmp(argv[1],"video-fork-noise")) {
                run(18,6,1);  /* 原始读数只闪一拍，不足以判定出口。 */
                run(2,2,12);
                assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));
            }
            delta = wheel[1]-wheel[0];
            assert(delta > 0);
            for (i=0; i<3; ++i) {
                int old_delta = delta;
                run(18,6,1);  /* 左二与最右同时见线，原始、滤波、确认依次出现。 */
                delta = wheel[1]-wheel[0];
                assert(wheel[0]>0 && delta>=0 && delta<old_delta);
                if (i<2) assert(delta>0 && !strncmp(ring_label,"RING ARM",8));
            }
            assert(delta==0);  /* 真正确认出口的当拍，旧左差速必须为零。 */
            run(18,6,1);  /* 路线遥测每两拍更新一次。 */
            assert(stage()==5 && !strncmp(ring_label,"RING OUT",8));
            return 0;
        }
        run(5,0,4);
        assert(stage()==5 && !strncmp(ring_label,"RING OUT",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4, 6, 80);  /* 调用 run。 */
        advance_mm(160); run(4,6,2);  /* 调用 advance_mm，调用 run。 */
        /* 上环交点：斜穿，中央短暂露出，再扫到同一片黑线。 */
        if (!strcmp(argv[1],"video-sweep-exit")) {  /* 检查括号内判据的反向结果。 */
            unsigned seq[]={4,5,4,6,4,12,4,20,4,4};  /* 计算并保存seq[]。 */
            run(28,6,1); run(7,6,1); run(4,6,110);  /* 调用 run，调用 run，调用 run。 */
            run(20,0,1); run(12,0,1); run(6,0,1); run(5,0,1);  /* 调用 run，调用 run，调用 run，调用 run。 */
            run(0,0,1); run(6,0,1); run(12,0,1); run(20,0,1);  /* 调用 run，调用 run，调用 run，调用 run。 */
            assert(!strncmp(ring_label,"R7 SEEK",7));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(8,0,12); run(4,0,8); run(5,0,2); run(6,0,2);  /* 调用 run，调用 run，调用 run，调用 run。 */
            assert(wheel[0]>wheel[1] && !strncmp(ring_label,"R7 SEEK",7));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(8,0,2);  /* 调用 run。 */
            for(i=0;i<10;i++){front_bits=seq[i]; SysTick_Handler();}  /* 按初值、继续条件和步进依次处理各项。 */
            control_step();  /* 执行一次10毫秒控制，采样后决定轮速。 */
            assert(!strncmp(ring_label,"R7 RETURN",9));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(2,0,8); assert(wheel[0]<wheel[1]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
            return 0;  /* 返回0。 */
        }
        if (!strcmp(argv[1],"video-late-x")) {  /* 检查括号内判据的反向结果。 */
            run(28,6,1); run(7,6,1);  /* 调用 run，调用 run。 */
            run(4,6,3); run(8,6,9);  /* 调用 run，调用 run。 */
            assert(steering_reached(wheel[0]-wheel[1],160));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,95);  /* 调用 run。 */
            assert(stage()==7 && at_learning_limit(wheel[0]));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,380); run(31,6,2); run(4,6,30);  /* 调用 run，调用 run，调用 run。 */
            assert(stage()==7 && !message);  /* 校验模拟结果，不满足条件时报告失败。 */
            advance_mm(160);  /* 调用 advance_mm。 */
            for (i=0;i<90;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                int mean=(wheel[0]+wheel[1])/2, delta=wheel[0]-wheel[1];  /* 计算并保存mean。 */
                run(i>=30 && i<43 ? 8 : 4,6,1);  /* 调用 run。 */
                assert(wheel[0]+wheel[1]<=2*(int)PACE_LEARN_COMMAND);  /* 校验模拟结果，不满足条件时报告失败。 */
                assert((wheel[0]+wheel[1])/2<=mean+4);  /* 校验模拟结果，不满足条件时报告失败。 */
                assert(abs_i16(wheel[0]-wheel[1]-delta)<=16);  /* 校验模拟结果，不满足条件时报告失败。 */
            }
            run(31,6,4);  /* 调用 run。 */
            assert(stage()==8);  /* 校验模拟结果，不满足条件时报告失败。 */
            return 0;  /* 返回0。 */
        }
        if (!strcmp(argv[1],"video-timeout")) {  /* 检查括号内判据的反向结果。 */
            run(28,6,1); run(7,6,1);  /* 调用 run，调用 run。 */
            assert(!strncmp(ring_label,"R6 LOOP",7));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,99);  /* 调用 run。 */
            assert(!strncmp(ring_label,"R6 LOOP",7) && at_learning_limit(wheel[0]));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,1);  /* 调用 run。 */
            assert(!strncmp(ring_label,"R7 SEEK",7) && at_learning_limit(wheel[0]));  /* 校验模拟结果，不满足条件时报告失败。 */
            for (i=0;i<32;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                run(8,6,1);  /* 调用 run。 */
                assert(at_learning_limit((wheel[0]+wheel[1]+1)/2));  /* 校验模拟结果，不满足条件时报告失败。 */
                assert(wheel[0]<=DRIVER_COMMAND_LIMIT && wheel[1]<=DRIVER_COMMAND_LIMIT);  /* 校验模拟结果，不满足条件时报告失败。 */
            }
            assert(steering_reached(wheel[0]-wheel[1],160));  /* 校验模拟结果，不满足条件时报告失败。 */
            for (i=0;i<405;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                run(4,6,1);  /* 调用 run。 */
                assert(wheel[0]+wheel[1]<=2*(int)PACE_LEARN_COMMAND);  /* 校验模拟结果，不满足条件时报告失败。 */
            }
            assert(at_learning_limit(wheel[0]) && wheel[1]==wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(!strncmp(ring_label,"R7 SEEK",7));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(7,6,1); run(28,6,1); run(4,6,3);  /* 调用 run，调用 run，调用 run。 */
            assert(stage()==7 && !strncmp(ring_label,"R7 RETURN",9));  /* 校验模拟结果，不满足条件时报告失败。 */
            advance_mm(160); run(4,6,20); run(31,6,4); assert(stage()==8);  /* 调用 advance_mm，调用 run，调用 run，校验模拟结果，不满足条件时报告失败。 */
            return 0;  /* 返回0。 */
        } else if (!strcmp(argv[1],"video-fast") || !strcmp(argv[1],"video-same")) {  /* 前面分支未命中，任一条件成立时。 */
            short_x(28,7); run(4,6,2);  /* 调用 short_x，调用 run。 */
        } else if (!strcmp(argv[1],"video-diagonal")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
            run(7,6,3); run(4,6,52); run(28,6,3); run(4,6,52);  /* 调用 run，调用 run，调用 run，调用 run。 */
            assert(stage()==5); /* 两侧相隔过久 */
            run(28,6,1); run(0,0,1); run(7,6,1); run(4,6,4);  /* 调用 run，调用 run，调用 run，调用 run。 */
            assert(stage()==5); /* 中央中断 */
            run(4,6,52); run(7,6,1); run(4,6,28); run(28,6,1); run(4,6,2);  /* 调用 run，调用 run，调用 run，调用 run，调用 run。 */
        } else if (!strcmp(argv[1],"video-pulse")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
            run(31,6,1); run(4,6,8);  /* 调用 run，调用 run。 */
        } else if (!strcmp(argv[1],"short-ring")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
            run(28,6,1); run(7,6,1); run(4,6,8);  /* 调用 run，调用 run，调用 run。 */
        } else { run(30, 6, 4); run(15, 6, 4); run(4, 6, 22); run(31, 15, 12); }  /* 前面分支未命中，调用 run，调用 run，调用 run，调用 run。 */
        assert(stage() == 6);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4, 6, 34);  /* 调用 run。 */
        run(21,6,4); assert(stage()==6); run(4,6,8);  /* 调用 run，校验模拟结果，不满足条件时报告失败，调用 run。 */
        advance_mm(210); run(4,6,2);  /* 调用 advance_mm，调用 run。 */
        if (!strcmp(argv[1],"video-fast")) short_x(7,28);  /* 检查括号内判据的反向结果，调用 short_x。 */
        else if (!strcmp(argv[1],"video-same")) short_x(31,4);  /* 前面分支未命中，检查括号内判据的反向结果，调用 short_x。 */
        else if (!strcmp(argv[1],"video-diagonal")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
            run(7,6,1); run(4,6,28);  /* 调用 run，调用 run。 */
            assert(stage()==6);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(28,6,1);  /* 调用 run。 */
        } else if (!strcmp(argv[1],"video-pulse")) { run(7,6,1); run(31,6,1); run(28,6,1); }  /* 前面分支未命中，检查括号内判据的反向结果，调用 run，调用 run，调用 run。 */
        else if (!strcmp(argv[1],"short-ring")) { run(7,6,1); run(28,6,1); }  /* 前面分支未命中，检查括号内判据的反向结果，调用 run，调用 run。 */
        else { run(15, 6, 4); run(30, 6, 4); }  /* 前面分支未命中，调用 run，调用 run。 */
        if (!strcmp(argv[1],"video-diagonal")) {  /* 检查括号内判据的反向结果。 */
            for (i=0;i<28;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                if (i==0) assert(at_learning_limit(wheel[0]) && wheel[1]==wheel[0]);  /* i等于0时，校验模拟结果，不满足条件时报告失败。 */
                run(i<14 ? 1 : 16, i<14 ? 1 : 8, 1);  /* 调用 run。 */
                if (i==13) assert(wheel[0]<wheel[1]);  /* i等于13时，校验模拟结果，不满足条件时报告失败。 */
                if (i==27) assert(wheel[0]>wheel[1]);  /* i等于27时，校验模拟结果，不满足条件时报告失败。 */
            }
        }
        run(4, 6, 20);  /* 调用 run。 */
        if (!strncmp(argv[1],"video-",6)) {  /* 检查括号内判据的反向结果。 */
            int speed;  /* 本句完成前面启动的计算或调用。 */
            assert(stage()==7 && !strncmp(ring_label,"R7 RETURN",9));  /* 校验模拟结果，不满足条件时报告失败。 */
            if (!strcmp(argv[1],"video-normal")) run(4,6,90);  /* 检查括号内判据的反向结果，调用 run。 */
            if (!strcmp(argv[1],"video-return-bend")) {  /* 检查括号内判据的反向结果。 */
                run(4,6,50); run(1,6,35); run(2,6,38);  /* 调用 run，调用 run，调用 run。 */
                assert(wheel[1]-wheel[0]>100 && wheel[0]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
                run(6,6,15); assert(wheel[1]-wheel[0]>60);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
                run(4,6,60); assert(wheel[0]==wheel[1] && at_learning_limit(wheel[0]));  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
            }
            if (!strcmp(argv[1],"video-front-only")) {  /* 检查括号内判据的反向结果。 */
                int side;  /* 本句完成前面启动的计算或调用。 */
                for (side=1;side<=16;side*=2) {  /* 按初值、继续条件和步进依次处理各项。 */
                    if (side==4) continue;  /* 侧向等于4时，跳过本轮剩余工作。 */
                    run(side,0,7);  /* 调用 run。 */
                    assert(stage()==7 && (side<4 ? wheel[0]<wheel[1] : wheel[0]>wheel[1]));  /* 校验模拟结果，不满足条件时报告失败。 */
                    run(4,0,24);  /* 调用 run。 */
                }
            }
            if (!strcmp(argv[1],"video-exit-edge")) {  /* 检查括号内判据的反向结果。 */
                run(4,6,20);  /* 调用 run。 */
                run(31,6,2);  /* 调用 run。 */
                assert(stage()==7 && g_car.track.phase!=END_DRIVE);  /* 校验模拟结果，不满足条件时报告失败。 */
                run(2,6,14);  /* 调用 run。 */
                assert(stage()==7 && wheel[0]<wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
                run(4,6,20); run(8,6,14);  /* 调用 run，调用 run。 */
                assert(stage()==7 && wheel[0]>wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
                run(4,6,25);  /* 调用 run。 */
            }
            advance_mm(150); run(4,6,2);  /* 调用 advance_mm，调用 run。 */
            speed = (wheel[0]+wheel[1])/2;  /* 计算并保存前进速度目标。 */
            for (i=0;i<10;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                run(31,6,1);  /* 调用 run。 */
                assert(wheel[0]>=speed && wheel[0]<=speed+OUTPUT_RAMP_ACCEL+8);  /* 校验模拟结果，不满足条件时报告失败。 */
                speed=wheel[0];  /* 计算并保存前进速度目标。 */
            }
            assert(status_title && !strcmp(status_title,"crossing 2"));  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(stage()==8 && wheel[0]==speed && wheel[1]==speed);  /* 校验模拟结果，不满足条件时报告失败。 */
            for (i=0;i<60;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                run(28,15,1);  /* 调用 run。 */
                assert(wheel[0]>=speed && wheel[0]<=speed+OUTPUT_RAMP_ACCEL+8 && wheel[1]==wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
                speed=wheel[0];  /* 计算并保存前进速度目标。 */
            }
            assert(at_learning_limit(speed));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(31,15,1);  /* 调用 run。 */
            assert(g_car.track.state!=RUN_FINISH);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,20);  /* 调用 run。 */
            assert(!strcmp(status_title,"crossing 2") && !strncmp(ring_label,"END WAIT",8));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(2,2,12); assert(wheel[0]<wheel[1]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
            if (!strcmp(argv[1],"video-park-heading")) {  /* 检查括号内判据的反向结果。 */
                run(4,2,20); run(31,15,1);  /* 调用 run，调用 run。 */
                s_encoder_total[AT8236_CH_FL]+=200;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]+=200;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
                ++total_frame; run(31,15,6);  /* 有效累计帧计数加一，调用 run。 */
                assert(wheel[0]>wheel[1] && wheel[0]+wheel[1]==2*BASE_SPEED_ALIGN);  /* 校验模拟结果，不满足条件时报告失败。 */
                return 0;  /* 返回0。 */
            }
            run(4,6,20); run(7,6,2);  /* 调用 run，调用 run。 */
            if (!strcmp(argv[1],"video-finish-between")) {  /* 检查括号内判据的反向结果。 */
                unsigned n = (PAIR_COUNTS(FINISH_RUN_MM)+1u)/2u;  /* 计算并保存n。 */
                assert(encoder_query_due(g_control_ticks,g_control_ticks-2));  /* 校验模拟结果，不满足条件时报告失败。 */
                skip_finish_frame=1;  /* 将skip_finish_frame置为1。 */
                run(15,6,1);  /* 调用 run。 */
                skip_finish_frame=0;  /* 清零或复位skip_finish_frame。 */
                s_encoder_total[AT8236_CH_FL]+=40;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]-=40;  /* s_encoder_total[AT8236_CH_FR]扣除右侧量。 */
                run(30,6,1);  /* 调用 run。 */
                s_encoder_total[AT8236_CH_FL]+=n-30;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]-=n-30;  /* s_encoder_total[AT8236_CH_FR]扣除右侧量。 */
                total_frame++; run(0,0,1);  /* 有效累计帧计数加一，调用 run。 */
                assert(wheel[0]>0 && wheel[1]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
                s_encoder_total[AT8236_CH_FL]+=10;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]-=10;  /* s_encoder_total[AT8236_CH_FR]扣除右侧量。 */
                total_frame++; run(0,0,1);  /* 有效累计帧计数加一，调用 run。 */
                assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
                return 0;  /* 返回0。 */
            }
            run(15,6,1);  /* 调用 run。 */
            assert(g_car.track.phase!=END_DRIVE);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(30,6,1);  /* 调用 run。 */
            if (!strcmp(argv[1],"video-park-left") || !strcmp(argv[1],"video-park-right")) {  /* 任一条件成立时。 */
                int sign=!strcmp(argv[1],"video-park-left") ? 1 : -1;  /* 按条件选择两个候选值之一，写入方向符号。 */
                s_encoder_total[AT8236_CH_FL]+=300-sign*40;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]+=300+sign*40;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
                ++total_frame; run(31,15,5);  /* 有效累计帧计数加一，调用 run。 */
                assert(sign*(wheel[0]-wheel[1])>0 && wheel[0]+wheel[1]==2*BASE_SPEED_ALIGN);  /* 校验模拟结果，不满足条件时报告失败。 */
                s_encoder_total[AT8236_CH_FL]+=150+sign*40;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                s_encoder_total[AT8236_CH_FR]+=150-sign*40;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
                ++total_frame; run(0,0,8);  /* 有效累计帧计数加一，调用 run。 */
                assert(wheel[0]==wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
                return 0;  /* 返回0。 */
            }
            if (!strcmp(argv[1],"video-finish-offline")) {  /* 检查括号内判据的反向结果。 */
                run(0,0,16);  /* 调用 run。 */
                assert(!wheel[0] && !wheel[1] && !strcmp(message,"NO ENC"));  /* 校验模拟结果，不满足条件时报告失败。 */
                return 0;  /* 返回0。 */
            }
            if (!strcmp(argv[1],"video-finish-stale") || !strcmp(argv[1],"video-finish-one-wheel")) {  /* 任一条件成立时。 */
                assert(g_car.track.phase==END_DRIVE);  /* 校验模拟结果，不满足条件时报告失败。 */
                for (i=0;i<75;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                    total_frame++;  /* 有效累计帧计数加一。 */
                    if (!strcmp(argv[1],"video-finish-one-wheel")) s_encoder_total[AT8236_CH_FL]+=10;  /* 检查括号内判据的反向结果，s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
                    run(0,0,1);  /* 调用 run。 */
                }
                assert(!wheel[0] && !wheel[1] && !strcmp(message,"NO MOVE"));  /* 校验模拟结果，不满足条件时报告失败。 */
                return 0;  /* 返回0。 */
            }
            check_finish_distance();  /* 调用 check_finish_distance。 */
            assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
            printf("PASS %s speed=%d\n",argv[1],speed); return 0;  /* 调用 printf。 */
        }
        /* 出上环时支线再次扫过右外探头，随后前排全白、中排仍在线。 */
        run(16, 6, 22); run(0, 2, 40);  /* 调用 run，调用 run。 */
        assert(!message && stage() == 7 && wheel[0] > 0 && wheel[1] > wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4, 6, 90);  /* 调用 run。 */
        assert(stage() == 7 && wheel[0] == wheel[1] && at_learning_limit(wheel[0]));  /* 校验模拟结果，不满足条件时报告失败。 */
        if (!strcmp(argv[1],"video-lower-pulse")) {
            advance_mm(145); run(4,6,10);  /* 上方交点离开后已确认原道。 */
            short_x(31,4); run(4,6,3);  /* 3 ms全黑，控制拍只读到恢复后的中央线。 */
            assert(stage()==8 && wheel[0]>0 && wheel[0]==wheel[1]);
            run(4,6,12); run(31,0,1); check_finish_distance();
            assert(g_car.track.state==RUN_FINISH && displayed_ms>0);
            return 0;
        }
        if (!strcmp(argv[1],"post-ring-obstacle")) {  /* 检查括号内判据的反向结果。 */
            run(2,1,35); /* 前排左内、中排左外：整车带偏差，仍有一致的窄线证据 */
            next_echo=14; run(2,1,7); next_echo=13; run(2,1,1);  /* 设置下一回波，取值为14，调用 run，设置下一回波，取值为13，调用 run。 */
            assert(g_car.avoid.state==AVOID_LEFT);  /* 校验模拟结果，不满足条件时报告失败。 */
            puts("PASS post-ring-obstacle"); return 0;  /* 调用 puts。 */
        }
        advance_mm(110); run(4,6,2);  /* 调用 advance_mm，调用 run。 */
        if (!strncmp(argv[1],"return-test-",12)) {  /* 检查括号内判据的反向结果。 */
            int gap = !strcmp(argv[1],"return-test-gap");  /* 计算并保存间隙。 */
            int edge = gap ? 4 : atoi(argv[1]+12);  /* 按条件选择两个候选值之一，写入edge。 */
            for (i=0;i<24;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                int bits = i<18 ? edge : 31;  /* 设置本拍黑线位，取值为按条件选择两个候选值之一。 */
                run(bits, gap ? 0 : 6, 1);  /* 调用 run。 */
                if (!at_learning_limit(wheel[0]) || !at_learning_limit(wheel[1])) {  /* 任一条件成立时。 */
                    fprintf(stderr,"%s %d ms bits=%d R%u L%d R%d\n",argv[1],10*i,bits,stage(),wheel[0],wheel[1]);  /* 调用 fprintf。 */
                    return 1;  /* 返回1。 */
                }
            }
            assert(stage()==8);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,10); run(31,0,1); check_finish_distance();  /* 调用 run，调用 run，调用 check_finish_distance。 */
            assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
            printf("PASS %s\n",argv[1]);  /* 调用 printf。 */
            return 0;  /* 返回0。 */
        }
        /* 上交点不能误计为下方十字。 */
        assert(g_car.track.state != RUN_FINISH && wheel[0]>0 && wheel[1]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(31,15,1);  /* 调用 run。 */
        assert(at_learning_limit(wheel[0]) && wheel[1]==wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4,6,10); run(31,0,1); check_finish_distance();  /* 调用 run，调用 run，调用 check_finish_distance。 */
        assert(g_car.track.state == RUN_FINISH && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4,6,90); run(0,0,99); run(2,0,1); run(0,0,100);  /* 调用 run，调用 run，调用 run，调用 run。 */
        assert(message && !strcmp(message,"END") && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL] += (20u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q) + 1u;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
        run(4,6,2);  /* 调用 run。 */
        assert(message && !strcmp(message, "END") && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
    } else if (!strcmp(argv[1], "small-ring")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        /* 小半径环岛的单圈出圆：窗口按两前轮行程差（=轮距×净转角）开放，
         * 与环岛半径无关。内轮 420 mm、外轮 920 mm 时行程差 500 mm ≈ 3.3 rad，
         * 同一圈就能认出分叉出口。原实现按前左内轮 1225 mm 折算，这种小环
         * 第一圈永远不够，只能再绕一圈，正是"绕两圈才出去"的成因。 */
        run(31, 15, 10); run(4, 6, 90);  /* 调用 run，调用 run。 */
        assert(stage() == 1);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0; i<3; ++i) { run(6, 2, 10); run(12, 4, 10); }  /* 按初值、继续条件和步进依次处理各项。 */
        assert(stage() == 1);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(5, 6, 7); run(4, 6, 8);  /* 调用 run，调用 run。 */
        assert(stage() == 3);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(1, 2, 40); assert(stage() == 3); /* 先见左外沿，随后才分辨出左支和底线 */
        run(5, 6, 5); assert(stage() == 4); total_frame++;  /* 调用 run，校验模拟结果，不满足条件时报告失败，有效累计帧计数加一。 */
        /* 入圆后先沿真实单线走够最短进环时间和单线证据。 */
        run(4, 6, 130);  /* 调用 run。 */
        /* 内轮 300 mm / 外轮 660 mm：行程差 360 mm ≈ 2.4 rad，窗口未开，分叉不生效。 */
        s_encoder_total[AT8236_CH_FL] = 300u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
        s_encoder_total[AT8236_CH_FR] = 660u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存s_encoder_total[AT8236_CH_FR]。 */
        total_frame++;  /* 有效累计帧计数加一。 */
        run(4, 6, 4); run(5, 6, 6);  /* 调用 run，调用 run。 */
        assert(stage() == 4);  /* 校验模拟结果，不满足条件时报告失败。 */
        /* 内轮 420 mm / 外轮 920 mm：行程差 500 mm，窗口开放，同一圈出圆。 */
        s_encoder_total[AT8236_CH_FL] = 420u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存s_encoder_total[AT8236_CH_FL]。 */
        s_encoder_total[AT8236_CH_FR] = 1320u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* 计算并保存s_encoder_total[AT8236_CH_FR]。 */
        total_frame++; run(4,6,LOWER_EXIT_DELAY_TICKS);  /* 有效累计帧计数加一，调用 run。 */
        run(18,1,4);  /* 调用 run。 */
        assert(stage()==4);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(2,1,20); run(18,1,4);  /* 调用 run，调用 run。 */
        assert(stage()==5 && !strncmp(ring_label,"RING OUT",8)); /* 中排仍偏左也允许交接。 */
        puts("PASS small-ring");  /* 调用 puts。 */
        return 0;  /* 返回0。 */
    } else if (!strcmp(argv[1], "rejoin-hint")) {  /* 前面分支未命中，检查括号内判据的反向结果。 */
        /* 右转回线时里程预算漂移：前排预测横向位置 53 mm，超出 35 mm 的
         * 严格窗口，但仍在两条探头间距内；黑线先压在左侧内探头。
         * 旧的"预算横向位置 ≤35 mm 才认"会把它丢掉，现在先进入 stripe 跟随。 */
        avoid_t a; sensor_t s={0}; int16_t l,r;  /* 声明a，计算并保存s，声明左、右。 */
        avoid_init(&a); a.state=AVOID_BACK; a.encoder_tick=100;  /* 清空绕障状态并标记距离未知，设置运行阶段，取值为斜行寻线，设置最近有效编码器帧时刻，取值为100。 */
        a.encoder_frame=total_frame; a.sign_l=a.sign_r=1;  /* 设置累计编码器帧序号，取值为有效累计帧计数，计算并保存方向符号左。 */
        a.lateral_mm=100.0f; a.heading_rad=-0.4f;   /* 预算前排在 100+120·sin(-0.4)≈53 mm */
        mid_valid=1; mid_mask=6;  /* 将中排线形有效标志置为1，设置中排四路位图，取值为6。 */
        ++total_frame;  /* 有效累计帧计数加一。 */
        sensor_select(&s,2);                          /* 黑线落在左侧内探头 */
        assert(avoid_step(&a,100,-1,1,&s,&l,&r));  /* 校验模拟结果，不满足条件时报告失败。 */
        /* 斜切时会绕前探头转向：外侧轮向前、内侧轮可短暂反转。 */
        assert(a.state==AVOID_BACK && a.stripe_state && r>0 && l<r);  /* 校验模拟结果，不满足条件时报告失败。 */
        puts("PASS rejoin-hint"); return 0;  /* 调用 puts。 */
    } else {  /* 前面分支未命中。 */
        /* 起点十字、直线摇摆、略过第一处分叉、第二处分叉入圆。 */
        run(31, 15, 10); run(4, 6, 90);  /* 调用 run，调用 run。 */
        assert(stage() == 1);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0; i<3; ++i) { run(6, 2, 10); run(12, 4, 10); }  /* 按初值、继续条件和步进依次处理各项。 */
        assert(stage() == 1);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(5, 6, 7); run(4, 6, 8);  /* 调用 run，调用 run。 */
        assert(stage() == 3);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(1, 2, 40); assert(stage() == 3); /* 先见左外沿，随后才分辨出左支和底线 */
        run(5, 6, 5); assert(stage() == 4); total_frame++;  /* 调用 run，校验模拟结果，不满足条件时报告失败，有效累计帧计数加一。 */
        run(4, 6, 100);  /* 调用 run。 */
        run(16,4,3); assert(!g_car.sensor.lost && g_car.sensor.error==200 && stage()==4);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(16,4,30); assert(wheel[0]>wheel[1]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(2, 2, 310);  /* 调用 run。 */
        inner = wheel[1] - wheel[0];  /* 计算并保存内侧。 */
        run(1, 1, 60);  /* 调用 run。 */
        assert(inner > 0 && wheel[1] - wheel[0] >= inner && wheel[0] < 0 && wheel[1] > 0);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(7, 6, 12); assert(stage() == 4); /* 一簇宽线不会提前出圆 */
        total_frame++; run(4,6,8); run(5,6,8); assert(stage()==4); /* 已见分叉但轮程不足 */
        run(4,6,LOWER_EXIT_DELAY_TICKS); /* 低速参考版的入环保护为3秒。 */
        if (!strcmp(argv[1], "both-wheel-distance")) {  /* 检查括号内判据的反向结果。 */
            s_encoder_total[AT8236_CH_FL] += 1600u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
            s_encoder_total[AT8236_CH_FR] += 2410u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
        } else if (!strcmp(argv[1], "outer-wheel-route"))  /* 前面分支未命中，检查括号内判据的反向结果。 */
            s_encoder_total[AT8236_CH_FR] -= 2410u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* s_encoder_total[AT8236_CH_FR]扣除右侧量。 */
        else s_encoder_total[AT8236_CH_FL] += 1500u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        total_frame++;  /* 不论模拟哪一侧，都要通知控制器这是一帧新数据。 */
        run(4,6,8); run(20,6,8); run(14,6,8); assert(stage()==4);  /* 调用 run，调用 run，调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(16,6,20);  /* 调用 run。 */
        assert(stage()==4 && g_car.sensor.error==200 && !g_car.sensor.lost && wheel[0]>wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0;i<10;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            run(0,0,1);  /* 调用 run。 */
            assert(stage()==4 && wheel[0]>wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        run(1,2,30);  /* 调用 run。 */
        assert(stage()==4 && g_car.sensor.error==-200 && !g_car.sensor.lost && wheel[1]>wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4,6,25);  /* 调用 run。 */
        if (!strcmp(argv[1],"ring-no-marker")) {  /* 检查括号内判据的反向结果。 */
            run(4,6,38);  /* 调用 run。 */
            assert(stage()==4); /* 车轮未走，即使两排都居中也不能交接。 */
            advance_mm(200); run(4,6,4);  /* 调用 advance_mm，调用 run。 */
            assert(stage()==4); /* 单轮行程不足以证明直行。 */
            s_encoder_total[AT8236_CH_FR] += 200u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;  /* s_encoder_total[AT8236_CH_FR]累加右侧增量。 */
            total_frame++;  /* 有效累计帧计数加一。 */
            run(4,6,4);  /* 调用 run。 */
            assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));  /* 校验模拟结果，不满足条件时报告失败。 */
            puts("PASS ring-no-marker");  /* 调用 puts。 */
            return 0;  /* 返回0。 */
        }
        if (!strcmp(argv[1],"ring-center-arc")) {
            /* 模拟编码器暂时不更新。中央探头连续压线也不能改成等速直走。 */
            run(2,6,12);
            for (i=0;i<65;i++) {
                run(4,6,1);
                assert(stage()==4 && wheel[1]-wheel[0]>=50 && !message);
            }
            run(18,6,6); run(2,2,20);
            run(4,6,40);
            assert(stage()==4 && wheel[1]-wheel[0]>=50);
            run(18,6,5); run(4,6,20);
            assert(stage()==5 && wheel[0]==wheel[1] && wheel[0]>0);
            return 0;
        }
        if (!strcmp(argv[1],"rear-right-gap")) {
            /* 后方交点前只有最右见黑，接着短白。交点确认后右两路交替见线。 */
            run(2,6,20);
            for (i=0;i<10;i++) {
                run(i<6 ? 16 : 0,6,1);
                assert(stage()==4 && wheel[1]>wheel[0] && !message);
            }
            assert(wheel[0]+wheel[1]>=240);  /* 短干扰不能让平均轮令降到找线档。 */
            run(18,6,5);
            for (i=0;i<20;i++) {
                run(i<4 ? 16 : i<8 ? 24 : i<17 ? 8 : 0,0,1);
                assert(stage()==4 && wheel[1]>wheel[0] && !message);
            }
            run(18,6,6); assert(stage()==4);
            run(2,2,20); run(18,6,5);
            assert(stage()==5 && !strncmp(ring_label,"RING OUT",8));
            return 0;
        }
        run(16,6,4); run(0,6,4); run(14,6,3);  /* 调用 run，调用 run，调用 run。 */
        assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        run(18,6,18); run(0,0,4); run(4,6,5); run(18,6,12);  /* 调用 run，调用 run，调用 run，调用 run。 */
        assert(stage()==4 && !strncmp(ring_label,"RING ARM",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        if (!strcmp(argv[1],"rear-fork-straight")) {  /* 检查括号内判据的反向结果。 */
            run(4,6,32); run(16,6,8);  /* 调用 run，调用 run。 */
            assert(stage()==4 && wheel[1]>wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(18,6,8);  /* 调用 run。 */
            assert(stage()==4);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        run(2,2,20);  /* 调用 run。 */
        run(!strcmp(argv[1],"outer-wheel-route") ? 22 : 18,6,4);  /* 调用 run。 */
        assert(stage()==5);  /* 校验模拟结果，不满足条件时报告失败。 */
        /* 出口中央、旧圆弧左一/左二、全白交替：不应重新给左转轮差。 */
        assert(ring_label && !strncmp(ring_label,"RING OUT",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        if (!strcmp(argv[1],"connector-sweep") || !strcmp(argv[1],"connector-blink")) {
            run(4,6,130); advance_mm(150); run(4,6,20);
            assert(stage()==5 && !strncmp(ring_label,"LINE OK",7));
            run(2,6,10);
            if (!strcmp(argv[1],"connector-blink")) {
                /* 交替见线与漏读持续超过旧超时，中排仍居中。 */
                for(i=0;i<80;i++){ run(0,6,2); run(2,6,1); }
                run(4,6,50);
                assert(!message && wheel[0]>0 && wheel[1]>0);
            } else {
                run(0,0,75); assert(!message && wheel[1]>wheel[0]);
                run(0,0,70); assert(!message && wheel[1]<wheel[0]);
                run(0,0,70); assert(message && !strcmp(message,"LOST LINE") && !wheel[0] && !wheel[1]);
            }
            return 0;
        }
        if (!strcmp(argv[1],"front-handoff")) {  /* 检查括号内判据的反向结果。 */
            run(6,0,170);  /* 调用 run。 */
            assert(!strncmp(ring_label,"LINE OK",7));  /* 校验模拟结果，不满足条件时报告失败。 */
            run(1,2,30);  /* 调用 run。 */
            assert(wheel[1]>wheel[0] && !message);  /* 校验模拟结果，不满足条件时报告失败。 */
            puts("PASS front-handoff");  /* 调用 puts。 */
            return 0;  /* 返回0。 */
        }
        run(16,6,4); assert(g_car.sensor.lost && stage()==5);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(1,6,4); assert(g_car.sensor.lost && stage()==5);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        for (i=0;i<12;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            run(2,1,1); /* 两排同时扫到旧左弧，检查实际发送的轮令。 */
            assert(wheel[1]<=wheel[0] && wheel[1]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        run(4,8,12); assert(wheel[1]<=wheel[0]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(2,6,85); /* 保证后续测试覆盖保护结束后的中排航向反馈。 */
        run(4,6,18);  /* 调用 run。 */
        for (i=0;i<3;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            run(4,1,3); assert(abs_i16(wheel[0]-wheel[1])<=4);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
            run(4,8,3); assert(abs_i16(wheel[0]-wheel[1])<=4);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        }
        run(4,8,10); assert(abs_i16(wheel[0]-wheel[1])>4);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(4,6,12);  /* 调用 run。 */
        /* 切口左弧持续压左二，中排居中；随后前排短白，也应继续接直线。 */
        run(6,6,12); run(2,6,20);  /* 调用 run，调用 run。 */
        assert(abs_i16(wheel[0]-wheel[1])<=4);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(0,6,22);  /* 调用 run。 */
        assert(wheel[0]>0 && wheel[1]>0 && !strncmp(ring_label,"RING OUT",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        run(0,0,24); run(1,1,10);  /* 调用 run，调用 run。 */
        assert(!strncmp(ring_label,"EXIT SEEK",9) && wheel[0]==wheel[1] && wheel[0]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        if (!strcmp(argv[1],"exit-seek-stop")) {  /* 检查括号内判据的反向结果。 */
            run(2,1,80);  /* 调用 run。 */
            assert(message && !strcmp(message,"LOST LINE") && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
            puts("PASS exit-seek-stop");  /* 调用 puts。 */
            return 0;  /* 返回0。 */
        }
        run(4,6,6);  /* 调用 run。 */
        assert(!strncmp(ring_label,"RING OUT",8));  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0; i<3; ++i) {  /* 按初值、继续条件和步进依次处理各项。 */
            run(2,6,3); run(1,6,3); run(0,6,3);  /* 调用 run，调用 run，调用 run。 */
            assert(stage()==5 && wheel[0]>0 && wheel[1]>0 && abs_i16(wheel[0]-wheel[1])<=4);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(4,6,4);  /* 调用 run。 */
        }
        run(4,6,65); advance_mm(55); run(21,6,30); /* 两端都压线，中央仍按单线直行 */
        assert(stage()==5 && wheel[0]>0 && wheel[1]>0 && abs_i16(wheel[0]-wheel[1])<=4);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4,6,4); advance_mm(SENSOR_ROW_GAP_MM+5); run(4, !strcmp(argv[1],"outer-wheel-route") ? 0 : 6, 90); assert(stage() == 5);  /* 调用 run。 */
        /* 分叉的第一拍也不能将340的巡航速度直接压成150。 */
        for(i=0;i<8;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            int l=wheel[0], r=wheel[1];  /* 计算并保存左。 */
            run(5,6,1);  /* 调用 run。 */
            assert(abs_i16(l-wheel[0])<=24 && abs_i16(r-wheel[1])<=24);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        run(21,6,10); run(20,6,8);  /* 调用 run，调用 run。 */
        assert(stage()==5 && abs_i16(wheel[0]-wheel[1])<=4);  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(ring_label && !strncmp(ring_label,"LINE OK",7));  /* 校验模拟结果，不满足条件时报告失败。 */
        advance_mm(10); run(4, 0, 65); /* 仅前排稳定居中也能从低速升至巡航 */
        assert(at_learning_limit(wheel[0]) && wheel[1] == wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(4,0,2); run(4,6,6);  /* 调用 run，调用 run。 */
        assert(at_learning_limit(wheel[0]) && wheel[1] == wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL] += 10000;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
        total_frame++; run(4, 6, 25);  /* 有效累计帧计数加一，调用 run。 */
        assert(at_learning_limit(wheel[0]) && wheel[1] == wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(5,6,5); assert(stage()==5); /* 左侧分簇不能提前进入半速小圈 */
        run(2,6,20); assert(stage()==5 && wheel[1]>wheel[0]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(4,6,20);  /* 调用 run。 */
        run(28,6,2);  /* 调用 run。 */
        for (i=0;i<10;i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            int l=wheel[0], r=wheel[1];  /* 计算并保存左。 */
            run(i ? 1 : 7, i ? 15 : 6,1);  /* 调用 run。 */
            assert(abs_i16(l-wheel[0])<=30 && abs_i16(r-wheel[1])<=30);  /* 校验模拟结果，不满足条件时报告失败。 */
            assert(abs_i16(wheel[0]-wheel[1])<=abs_i16(l-r));  /* 校验模拟结果，不满足条件时报告失败。 */
            /* 过线时允许从上拍轮速逐步收速，不能追随左支线。 */
            if(i>=5) assert(at_learning_limit(wheel[0]) && wheel[1]==wheel[0]); /* 入口仅最左路压到支线，不应被带偏 */
        }
        assert(stage()==6 && wheel[0]==wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(2, 6, 11);  /* 调用 run。 */
        assert(wheel[0] < wheel[1] && at_learning_limit((wheel[0]+wheel[1]+1)/2)); /* 内侧重新接线后才允许转弯 */
        if (!strcmp(argv[1],"tight-cross-exit")) {  /* 检查括号内判据的反向结果。 */
            /* 入口后一直在弯上，内轮反转，中间偶尔漏一拍。 */
            for (i=0;i<3;i++) { run(8,6,12); run(0,6,2); }  /* 按初值、继续条件和步进依次处理各项。 */
            assert(stage()==6 && wheel[0]>0 && wheel[1]<wheel[0]);  /* 校验模拟结果，不满足条件时报告失败。 */
            advance_mm(210); run(8,6,2); run(7,6,2); run(28,6,4);  /* 调用 advance_mm，调用 run，调用 run，调用 run。 */
            assert(stage()==7);  /* 校验模拟结果，不满足条件时报告失败。 */
            puts("PASS tight-cross-exit"); return 0;  /* 调用 puts。 */
        }
        run(4,6,32); assert(stage()==6 && at_learning_limit(wheel[0]) && wheel[1]==wheel[0]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(12,6,10); assert(wheel[0]>wheel[1]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(4,6,2); assert(wheel[0]>wheel[1]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(24,6,6); assert(steering_reached(wheel[0]-wheel[1],240));  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(8,6,10); assert(wheel[0]>wheel[1]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        run(4,6,4);  /* 调用 run。 */
        advance_mm(210); run(4,6,2);  /* 调用 advance_mm，调用 run。 */
        run(7,6,4); run(28,6,4); run(4, 6, 90); assert(stage() == 7);  /* 调用 run，调用 run，调用 run，校验模拟结果，不满足条件时报告失败。 */
        advance_mm(110); run(4,6,2);  /* 调用 advance_mm，调用 run。 */
        if (!strcmp(argv[1],"finish-four")) {  /* 检查括号内判据的反向结果。 */
            run(8,4,14); /* 带着右纠偏接近十字 */
            run(27,4,1); /* 中央漏黑，其余四路见黑 */
            assert(message && !strcmp(message,"END RUN") && wheel[0]==wheel[1] && wheel[0]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(16,8,5); assert(wheel[0]>wheel[1] && wheel[1]>0);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
            run(16,8,8); assert(wheel[0]>wheel[1]);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        } else {  /* 前面分支未命中。 */
            run(31,6,10);  /* 调用 run。 */
            assert(wheel[0]==wheel[1] && wheel[0]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
            run(30,6,2); run(31,6,2);  /* 调用 run，调用 run。 */
            assert(g_car.track.state!=RUN_FINISH);  /* 校验模拟结果，不满足条件时报告失败。 */
        }
        run(4,6,90); assert(stage()==8);  /* 调用 run，校验模拟结果，不满足条件时报告失败。 */
        assert(message && !strcmp(message,"END RUN"));  /* 校验模拟结果，不满足条件时报告失败。 */
        assert(wheel[0]==wheel[1] && wheel[0]>0);  /* 校验模拟结果，不满足条件时报告失败。 */
        run(31,0,1); check_finish_distance();  /* 调用 run，调用 check_finish_distance。 */
        assert(g_car.track.state==RUN_FINISH && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        s_encoder_total[AT8236_CH_FL] += (20u * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q) + 1u;  /* s_encoder_total[AT8236_CH_FL]累加右侧增量。 */
        run(4,6,2);  /* 调用 run。 */
        assert(message && !strcmp(message, "END") && !wheel[0] && !wheel[1]);  /* 校验模拟结果，不满足条件时报告失败。 */
        for (i=0; i<4; ++i) assert(wheel[i] == 0);  /* 按初值、继续条件和步进依次处理各项。 */
    }
    printf("PASS %s\n",argv[1]);  /* 调用 printf。 */
    return 0;  /* 返回0。 */
}

#endif
void oled_show_encoder_jump(uint32_t a,uint32_t b,uint32_t c,uint32_t d) { (void)a;(void)b;(void)c;(void)d; }  /* 接口用途：更新显示 oled_show_encoder_jump。 */

