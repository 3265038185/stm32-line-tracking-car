/**
 ******************************************************************************
 * @file    main.c
 * @brief   循迹小车主程序（正式控制代码）
 *
 * 硬件：四轮霍尔编码器TT马达（松甲AT8236板，串口闭环 $Car）
 *       5 路 TCRT5000 循迹传感器（黑线输出高电平）
 *
 * 控制：循迹误差 → PD（外环）→ 差速量 steer
 *         左轮速度 = base - steer，右轮速度 = base + steer
 *         四个车轮统一发 AT8236 四通道闭环命令
 *
 * 阅读顺序：先看文件末尾 main，再看 control_step。每拍先读前排五路、中排四路和测距。
 * 避障接管时直接发送轮速并返回；普通循迹才继续判断路口、估算偏差和计算差速。
 * OLED 上的 L/R 是发给驱动板的目标值；判断轮子有没有真的转动要看编码器。
 ******************************************************************************
 */
/* 初学者导读
 * 沿 control_step 查一次轮令：先记 physical_mask（真实探头证据），再看 mask（当前路线选中的线），然后看 base 和 steer，最后查 output_left/right。即便传感器读数相同，路线阶段和前几拍的轮速不同，也会得到不同的实际指令。
 */
#include "main.h"  /* 引入main.h中的接口与类型。 */

car_state_t g_car;  /* 声明整车状态。 */

/* SysTick 计数（10ms 一次），主循环据此调度 control_step */
/* volatile 告诉编译器每次都去读这个变量。
 * SysTick 中断负责写，主循环负责读；
 * 数值增加 1 表示又过了一个控制周期。 */
static volatile uint32_t g_control_ticks;  /* 跨调用保留累计控制拍数。 */
static volatile uint8_t control_ms; /* 本拍内的毫秒位置，0..9 */

void afio_remap_config(void)  /* 接口用途：配置复用引脚映射。 */
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);   /* 释放 PB4 */
    GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);              /* OLED PB8/PB9 */
}

void gpio_led_init(void)  /* 接口用途：配置指示灯输出。 */
{
    GPIO_InitTypeDef g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Mode  = GPIO_Mode_Out_PP;  /* 设置引脚输入输出模式，取值为GPIO_Mode_Out_PP。 */
    g.GPIO_Speed = GPIO_Speed_50MHz;  /* 设置输出驱动速率，取值为GPIO_Speed_50MHz。 */
    g.GPIO_Pin   = LED_PIN;  /* 设置待配置引脚，取值为LED_PIN。 */
    GPIO_Init(LED_PORT, &g);  /* 应用引脚配置。 */
    GPIO_SetBits(LED_PORT, LED_PIN);      /* 默认熄灭 */
}

void signal_led_on(void)  { GPIO_ResetBits(LED_PORT, LED_PIN); }   /* 低电平点亮 */
static void signal_led_off(void) { GPIO_SetBits(LED_PORT, LED_PIN); }  /* 接口用途：关闭指示灯。 */

void systick_init(void)  /* 接口用途：设置系统节拍时钟。 */
{
    /* 72 MHz × 0.001 s = 72000 个核心时钟；CMSIS 内部写 LOAD=71999，同时使能计数和异常请求。 */
    if (SysTick_Config(SYSCLK_HZ / 1000u)) {  /* 求出判断式，非零才执行分支。 */
        while (1);  /* 条件为真就重复，条件失效后退出循环。 */
    }
}

void nvic_config(void)  /* 接口用途：配置中断优先级。 */
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);  /* 配置中断 NVIC_PriorityGroupConfig。 */
}

/* 交点很窄，可能在两次控制之间完整经过。中断只记录证据，
 * 主循环负责路线切换。事件序号只由中断写，避免读后清零丢事件。 */
/* 下方十字的全黑脉冲可能完全落在两个控制拍之间。只记即将执行的拍号，
 * 不在中断中改路线。上方X口仍使用单独的侧向扫线顺序。 */
static volatile uint32_t lower_black_tick;
static volatile uint32_t x_events;  /* 跨调用保留中断确认交点的次数。 */
enum { X_OFF, X_ENTRY, X_EXIT };  /* 按书写顺序给各阶段编号，首项默认从零开始。 */
static volatile uint8_t x_enabled, exit_scan;  /* 跨调用保留交点采样模式、出口从左向右的扫线进度。 */
void SysTick_Handler(void)  /* 接口用途：每毫秒采集交叉信号，累计十次通知主循环。 */
{
    static uint8_t sides, left_ms, right_ms, center_gap;  /* 跨调用保留已扫到的左右两侧、左侧持续见黑毫秒数、右侧持续见黑毫秒数、中央漏线毫秒数。 */
    static uint16_t age, scan_age;  /* 跨调用保留经过时间、出口序列持续毫秒数。 */
    static uint8_t all_black_ms;  /* 连续3个1 ms采样排除瞬时毛刺。 */
    static uint8_t previous_mode;  /* 跨调用保留上次模式。 */
    uint8_t mode = x_enabled;  /* 设置模式，取值为交点采样模式。 */
    if (mode != previous_mode) {  /* 模式不等于上次模式时。 */
        previous_mode = mode;  /* 设置上次模式，取值为模式。 */
        exit_scan = 0;  /* 清零或复位出口从左向右的扫线进度。 */
        scan_age = 0;  /* 清零或复位出口序列持续毫秒数。 */
        sides = left_ms = right_ms = center_gap = 0;  /* 计算并保存已扫到的左右两侧。 */
        age = 0;  /* 清零或复位经过时间。 */
    }
    if (mode == X_OFF) {
        uint16_t black = GPIO_ReadInputData(SENSOR_PORT);  /* 同一时刻读取前排五路。 */
        if (!SENSOR_BLACK_LEVEL) black = (uint16_t)~black;  /* 和主循环采用相同极性。 */
        if ((black & SENSOR_PIN_ALL) != SENSOR_PIN_ALL) all_black_ms = 0u;
        else if (all_black_ms < 3u && ++all_black_ms == 3u)
            lower_black_tick = g_control_ticks + 1u;  /* 一段宽黑只记一次，下拍后自动过期。 */
    }
    if (mode != X_OFF) {  /* 模式不等于X_OFF时。 */
        uint16_t pins = GPIO_ReadInputData(SENSOR_PORT);  /* 读取整个GPIO端口的电平快照，写入pins。 */
        uint16_t left = SENSOR1_PIN | SENSOR2_PIN;  /* 计算并保存左侧轮速目标。 */
        uint16_t right = SENSOR4_PIN | SENSOR5_PIN;  /* 计算并保存右侧轮速目标。 */
        all_black_ms = 0u;  /* 切到上方X口时清除下十字的未完成证据。 */
        if (!SENSOR_BLACK_LEVEL) pins = (uint16_t)~pins;  /* SENSOR_BLACK_LEVEL为零时，计算并保存pins。 */
        /* 出口只看前排。中央保持见黑时，分次记住左一、左二、右二、右一。
         * 同一次采样允许跨过相邻探头，窄交点不要求两路同时见黑。 */
        if (mode == X_EXIT) {  /* 模式等于X_EXIT时。 */
            if (!(pins & SENSOR3_PIN) || (exit_scan && ++scan_age > 500u))  /* 所列条件同时成立时。 */
                exit_scan = 0;  /* 清零或复位出口从左向右的扫线进度。 */
            if (pins & SENSOR3_PIN) {  /* 按位检查指定信号，依据结果决定是否执行。 */
                if (!exit_scan && (pins & SENSOR1_PIN)) {  /* 所列条件同时成立时。 */
                    exit_scan = 1;  /* 将出口从左向右的扫线进度置为1。 */
                    scan_age = 0;  /* 清零或复位出口序列持续毫秒数。 */
                }
                if (exit_scan == 1 && (pins & SENSOR2_PIN)) exit_scan = 2;  /* 所列条件同时成立时，设置出口从左向右的扫线进度，取值为2。 */
                if (exit_scan == 2 && (pins & SENSOR4_PIN)) exit_scan = 3;  /* 所列条件同时成立时，设置出口从左向右的扫线进度，取值为3。 */
                if (exit_scan == 3 && (pins & SENSOR5_PIN)) {  /* 所列条件同时成立时。 */
                    x_events++;  /* 中断确认交点的次数加一。 */
                    exit_scan = 0;  /* 清零或复位出口从左向右的扫线进度。 */
                }
            }
        } else {  /* 前面分支未命中。 */
            if (sides && ++age > 500u) sides = 0;  /* 所列条件同时成立时，清零或复位已扫到的左右两侧。 */
            if (!(pins & SENSOR3_PIN)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
                left_ms = right_ms = 0;  /* 计算并保存左侧持续见黑毫秒数。 */
                if (center_gap < 4u) center_gap++;  /* 中央漏线毫秒数小于4u时，中央漏线毫秒数加一。 */
                if (center_gap >= 4u) sides = 0;  /* 中央漏线毫秒数达到或超过4u时，清零或复位已扫到的左右两侧。 */
            } else {  /* 前面分支未命中。 */
                center_gap = 0;  /* 清零或复位中央漏线毫秒数。 */
                /* 每侧持续两毫秒才计入。两侧可以同时出现，也可任意先后。 */
                if ((pins & left) != left) left_ms = 0;  /* 按位检查指定信号，依据结果决定是否执行，清零或复位左侧持续见黑毫秒数。 */
                else if (left_ms < 2u) left_ms++;  /* 前面分支未命中，左侧持续见黑毫秒数小于2u时，左侧持续见黑毫秒数加一。 */
                if ((pins & right) != right) right_ms = 0;  /* 按位检查指定信号，依据结果决定是否执行，清零或复位右侧持续见黑毫秒数。 */
                else if (right_ms < 2u) right_ms++;  /* 前面分支未命中，右侧持续见黑毫秒数小于2u时，右侧持续见黑毫秒数加一。 */
                if (left_ms == 2u) { sides |= 1u; age = 0; }  /* 左侧持续见黑毫秒数等于2u时，已扫到的左右两侧置位，保留其他位，清零或复位经过时间。 */
                if (right_ms == 2u) { sides |= 2u; age = 0; }  /* 右侧持续见黑毫秒数等于2u时，已扫到的左右两侧置位，保留其他位，清零或复位经过时间。 */
                if (sides == 3u) {  /* 已扫到的左右两侧等于3u时。 */
                    x_events++;  /* 中断确认交点的次数加一。 */
                    sides = left_ms = right_ms = 0;  /* 计算并保存已扫到的左右两侧。 */
                }
            }
        }
    }
    if (++control_ms >= CONTROL_PERIOD_MS) {  /* 求出判断式，非零才执行分支。 */
        control_ms = 0;  /* 清零或复位本拍内的毫秒位置。 */
        g_control_ticks++;  /* 累计控制拍数加一。 */
    }
}

/*
 * 函数：abs_i16
 * 作用：返回 16 位控制误差的绝对值，用于判断是否进入弯道。
 */
static int16_t abs_i16(int16_t v)  /* 接口用途：取绝对值，比较偏差大小时忽略方向。 */
{
    return (v < 0) ? (int16_t)-v : v;  /* 按接口类型返回(v < 0) ? -v : v。 */
}


/*
 * 函数：send_telemetry_if_due
 * 作用：按 20 ms 周期发送循迹数据，供 VOFA+ 绘图和 MATLAB 保存。
 * 通道：error、steer、base、left_cmd、right_cmd。
 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
/* 800点环形缓存，只在主循环读写，写满后覆盖最早的数据。 */
#define TRACE_ROWS 800u  /* 定义编译期常量或宏 TRACE_ROWS。 */
typedef struct {  /* 为一组相关字段或取值定义类型。 */
    uint32_t tick;  /* 声明节拍编号。 */
    int16_t error, left, right;  /* 声明偏差、左侧轮速目标、右侧轮速目标。 */
    uint8_t mask;  /* 声明选出的支路线形。 */
    uint8_t middle_route; /* 高4位路线阶段，低4位中排位图；利用原结构体填充位 */
} trace_row_t;
static trace_row_t trace_rows[TRACE_ROWS];  /* 跨调用保留trace_rows[TRACE_ROWS]。 */
static uint16_t trace_write, trace_count, replay_index, replay_left;  /* 跨调用保留轨迹缓存写位置、轨迹缓存计数、回放下标、回放左。 */
static uint32_t replay_tick, first_tick;  /* 跨调用保留回放时刻、first_tick。 */
static uint8_t trace_frozen, trace_terminal, replay_detail;  /* 跨调用保留trace_frozen、轨迹缓存终止标志、replay_detail。 */

/* 停车后回放最近的轨迹。
 * detail 为非零时多输出中排和赛道阶段。
 * 数组写满会从头覆盖，所以最早一行可能在数组中间。 */
static void start_dump(uint8_t detail)  /* 接口用途：启动历史数据导出。 */
{
    at8236_set_speed_all(0, 0);  /* 向四轮下发同侧相同的闭环目标。 */
    trace_frozen = 1;  /* 将trace_frozen置为1。 */
    replay_detail = detail;  /* 设置replay_detail，取值为detail。 */
    replay_index = (trace_count == TRACE_ROWS) ? trace_write : 0;  /* 按条件选择两个候选值之一，写入回放下标。 */
    replay_left = trace_count;  /* 设置回放左，取值为轨迹缓存计数。 */
    first_tick = trace_rows[replay_index].tick;  /* 计算并保存first_tick。 */
    replay_tick = g_control_ticks;  /* 设置回放时刻，取值为累计控制拍数。 */
}

/* 每隔至少两拍发一行。
 * % TRACE_ROWS 表示取余数，读完数组末尾就回到下标 0。
 * replay_left 减到零表示已经发完。 */
static void replay_step(void)  /* 接口用途：推进记录回放。 */
{
    trace_row_t *row;  /* 声明行号。 */
    if (!replay_left || g_control_ticks - replay_tick < 2u) return;  /* 任一条件成立时，结束本次调用，控制权交还调用者。 */
    replay_tick = g_control_ticks;  /* 设置回放时刻，取值为累计控制拍数。 */
    row = &trace_rows[replay_index];  /* 计算并保存行号。 */
    if (replay_detail) {  /* replay_detail非零时。 */
        bluetooth_send_num((row->tick - first_tick) * CONTROL_PERIOD_MS);  /* 按十进制写入非负整数。 */
        bluetooth_send_str(",");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(row->mask);  /* 按十进制写入非负整数。 */
        bluetooth_send_str(",");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_firewater(row->middle_route & 15u, row->middle_route >> 4,
                                 row->error, row->left, row->right);  /* 向上位机提交五列数据。 */
    } else bluetooth_send_firewater((row->tick - first_tick) * CONTROL_PERIOD_MS,
                                    row->mask, row->error, row->left, row->right);  /* 前面分支未命中，向上位机提交五列数据。 */
    replay_index = (replay_index + 1u) % TRACE_ROWS;  /* 取余，使索引或计数按周期回绕，写入回放下标。 */
    replay_left--;  /* 回放左减一。 */
}
#endif  /* 结束条件编译范围。 */

#if USE_BLUETOOTH
/* 在20 ms串口抽样之前，每个10 ms控制拍记录一次。排除静止到起步和整车
 * 停车指令，避免计划中的刹停把行驶中真正的波动盖掉。单轮反转照常计入。 */
static void record_motion(int16_t left, int16_t right, uint8_t front, uint8_t route)
{
    motion_record_t *m = &g_car.motion;
    if ((left || right) && (m->prior_l || m->prior_r)) {
        uint16_t dl = (uint16_t)abs_i16(left - m->prior_l);
        uint16_t dr = (uint16_t)abs_i16(right - m->prior_r);
        uint16_t step = dl > dr ? dl : dr;
        if (step > m->peak) {
            m->peak = step;
            m->time_ms = pace_elapsed_ms(&g_car.pace, g_control_ticks);
            m->route = route;
            m->avoid = (uint8_t)g_car.avoid.state;
            m->front = front;
            m->from_l = m->prior_l;
            m->from_r = m->prior_r;
            m->to_l = left;
            m->to_r = right;
        }
    }
    m->prior_l = left;
    m->prior_r = right;
}
#endif

/* 实时五列依次为偏差、转向量、前进量、左轮令、右轮令。
 * 轮令是发给板子的目标值。
 * physical_mask 保留前排实际看到的位图；
 * route 和中排共存一个字节，方便停车后解释当时为什么转弯。 */
static void send_telemetry_if_due(int32_t error, int32_t steer,
                                  int32_t base, int32_t left_cmd,
                                  int32_t right_cmd, uint8_t physical_mask,
                                  uint8_t route, uint8_t terminal)  /* 接口用途：按周期记录轨迹并发送遥测。 */
{
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
    static uint8_t divider = 0;  /* 清零或复位divider。 */

    if (!trace_terminal) record_motion((int16_t)left_cmd, (int16_t)right_cmd, physical_mask, route);
    if (++divider < 2u && !(terminal && !trace_terminal)) return;  /* 所列条件同时成立时，结束本次调用，控制权交还调用者。 */
    divider = 0;  /* 清零或复位divider。 */
    if (!bluetooth_monitor_sonar(g_control_ticks))  /* 检查经过的节拍是否满足时间限制。 */
        bluetooth_send_firewater(error, steer, base, left_cmd, right_cmd);  /* 向上位机提交五列数据。 */
    if (trace_terminal) return;  /* 轨迹缓存终止标志非零时，结束本次调用，控制权交还调用者。 */
    trace_rows[trace_write].tick = g_control_ticks;  /* 设置节拍编号，取值为累计控制拍数。 */
    trace_rows[trace_write].mask = physical_mask;  /* 设置选出的支路线形，取值为前排滤波后的黑线位图。 */
    trace_rows[trace_write].middle_route = (route << 4) | mid_mask;  /* 左移到对应位再参与计算，写入trace_rows[trace_write].middle_route。 */
    trace_terminal = terminal;  /* 设置轨迹缓存终止标志，取值为终止标志。 */
    trace_rows[trace_write].error = (int16_t)error;  /* 计算并保存偏差。 */
    trace_rows[trace_write].left = (int16_t)left_cmd;  /* 计算并保存左侧轮速目标。 */
    trace_rows[trace_write].right = (int16_t)right_cmd;  /* 计算并保存右侧轮速目标。 */
    trace_write = (trace_write + 1u) % TRACE_ROWS;  /* 取余，使索引或计数按周期回绕，写入轨迹缓存写位置。 */
    if (trace_count < TRACE_ROWS) trace_count++;  /* 轨迹缓存计数小于TRACE_ROWS时，轨迹缓存计数加一。 */
#else  /* 编译另一种配置。 */
    (void)error;  /* 显式忽略该值，保留同一调用接口。 */
    (void)steer;  /* 显式忽略该值，保留同一调用接口。 */
    (void)base;  /* 显式忽略该值，保留同一调用接口。 */
    (void)left_cmd;  /* 显式忽略该值，保留同一调用接口。 */
    (void)right_cmd;  /* 显式忽略该值，保留同一调用接口。 */
    (void)physical_mask;  /* 显式忽略该值，保留同一调用接口。 */
    (void)route;  /* 显式忽略该值，保留同一调用接口。 */
    (void)terminal;  /* 显式忽略该值，保留同一调用接口。 */
#endif  /* 结束条件编译范围。 */
}

/*
 * 函数：update_oled_if_due
 * 作用：周期性刷新 OLED，避免每个 10 ms 控制周期都进行大量 I2C 传输。
 * 显示内容：E=循迹误差，L=左侧目标速度，R=右侧目标速度。
 */
static void update_oled_if_due(int16_t error, int16_t left_cmd,
                               int16_t right_cmd)  /* 接口用途：在刷新周期到达时提交状态。 */
{
    static uint8_t divider = 0;  /* 清零或复位divider。 */

    if (++divider < 50u) return;          /* 10 ms × 50 = 500 ms */
    divider = 0;  /* 清零或复位divider。 */

    oled_show_tuning(error, left_cmd, right_cmd);  /* 更新显示 oled_show_tuning。 */
}

/*
 * 函数：car_init
 * 作用：初始化小车运行所需的全部模块。
 * 顺序：底层外设 → 传感器 → 控制器 → 定时节拍。
 */
static void car_init(void)  /* 接口用途：完成整车外设和控制状态初始化。 */
{
    afio_remap_config();  /* 配置复用引脚映射。 */
    gpio_led_init();  /* 配置指示灯输出。 */
    nvic_config();  /* 配置中断优先级。 */

    at8236_init();                         /* 四个电机和四个编码器 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
    bluetooth_init();                      /* HC-05 或 USB-TTL */
#endif  /* 结束条件编译范围。 */
    sensor_init();                         /* 五路循迹传感器 */
    oled_init();                           /* OLED 没接也不会阻塞 */
    oled_show_tuning(0, 0, 0);              /* 显示初始状态 */
    ultrasonic_init();                     /* 超声波避障 */
    servo_init();                          /* HC-SR04 云台舵机 */
#if SERVO_SCAN_ON_START  /* 编译时选择对应实现。 */
    servo_scan_request();                  /* 上电先扫一遍（范围见 SERVO_SCAN_*），扫描期间不自动起步 */
#endif  /* 结束条件编译范围。 */

    pid_init(&g_car.pid);                  /* 加载 PID 默认参数 */
    odom_reset(&g_car.odom);               /* 清零里程 */
    track_init(&g_car.track);              /* 初始化循迹状态机 */
    avoid_init(&g_car.avoid);              /* 初始化避障状态机 */

    systick_init();                        /* 建立 10 ms 控制节拍 */
    signal_led_off();  /* 关闭指示灯。 */
    at8236_set_speed_all(0, 0);                  /* 上电先停止所有电机 */
}

/* 连贯循迹：有线走弧线，短丢线保留方向，持续丢线才原地找线。
 * 超时停车锁存，复位解除。所有计时使用SysTick，避免OLED耗时拉长保护时间。 */
/* 两排都使用前排探头间距的百分数作坐标，车体左负右正。 */
/* 两个前轮的路程绝对值之和。只在两轮都受命前进时近似车身沿线距离；
 * 用无符号差处理累计编码器跨过32位边界。 */
#define PAIR_COUNTS(mm) ((2u * ENCODER_COUNTS_PER_WHEEL_REV * (mm)) / WHEEL_CIRCUMFERENCE_MM_Q)  /* 定义编译期常量或宏 PAIR_COUNTS(mm。 */
#define PATH_SAMPLES (SENSOR_ROW_GAP_MM / 4u + 5u)  /* 定义编译期常量或宏 PATH_SAMPLES。 */
typedef struct {  /* 为一组相关字段或取值定义类型。 */
    uint32_t travel;  /* 声明累计轮程。 */
    int16_t error;  /* 声明偏差。 */
    uint8_t mask;  /* 声明选出的支路线形。 */
    uint8_t before_turn; /* 此点采在上一次调头前，中排必须亲自确认黑线 */
} front_record_t;

typedef enum { PATH_RESET, PATH_FORWARD, PATH_TURN } path_motion_t;  /* 为一组相关字段或取值定义类型。 */

static uint32_t encoder_step(uint32_t now, uint32_t previous)  /* 接口用途：计算跨计数器回绕的脉冲差。 */
{
    uint32_t delta = now - previous;  /* 计算并保存delta。 */
    return delta > 0x7fffffffu ? 0u - delta : delta;  /* 返回按条件选择两个候选值之一。 */
}

/* 每轮单独看累计脉冲。同侧一只轮转动不能掩盖另一只卡住。
 * 已发出的指令与下一目标同向且均达到起转区，才开始计时。 */
/* ch是板端轮通道；sent是上一拍真实命令，goal指向本拍待发送目标。只有真实命令足以驱动车轮且收到新的编码器帧，才有依据判断受阻。调用者根据返回值决定是否停车。 */
static uint8_t check_turn_wheel(unsigned ch, int16_t sent, int16_t *goal,
                                int16_t limit, uint32_t now, uint32_t frame)  /* 接口用途：检查单轮进展，必要时补偿或报告堵转。 */
{
    static struct {  /* 跨调用保留struct。 */
        uint32_t frame, sampled, moved, count;  /* 声明帧、sampled、moved、有效项数。 */
        int8_t direction;  /* 声明最近纠偏方向。 */
        uint8_t assist;  /* 声明助力。 */
    } wheel[4];
    int8_t sign = *goal < 0 ? -1 : 1;  /* 设置方向符号，取值为按条件选择两个候选值之一。 */
    uint32_t count = (uint32_t)at8236_encoder_total(ch);  /* 计算并保存有效项数。 */
    if (sign * sent < ARC_INNER_MIN || sign * *goal < ARC_INNER_MIN ||
        wheel[ch].direction != sign || now - wheel[ch].sampled > 160u / CONTROL_PERIOD_MS) {  /* 任一条件成立时。 */
        wheel[ch].direction = sign * sent >= ARC_INNER_MIN && sign * *goal >= ARC_INNER_MIN ? sign : 0;  /* 设置最近纠偏方向，取值为按条件选择两个候选值之一。 */
        wheel[ch].count = count;  /* 从count复制当前值，供后续处理。 */
        wheel[ch].sampled = wheel[ch].moved = now;  /* 计算并保存wheel[ch].sampled。 */
        wheel[ch].frame = frame;  /* 从frame复制当前值，供后续处理。 */
        wheel[ch].assist = 0;  /* 清零或复位助力。 */
    } else if (wheel[ch].frame != frame) {  /* 前面分支未命中，求出判断式，非零才执行分支。 */
        wheel[ch].frame = frame;  /* 从frame复制当前值，供后续处理。 */
        wheel[ch].sampled = now;  /* 设置wheel[ch].sampled，取值为当前控制拍。 */
        /* 以累计约半毫米为进展；单个噪声脉冲不会反复重置计时。 */
        if (encoder_step(count, wheel[ch].count) >= 7u) {  /* 求出判断式，非零才执行分支。 */
            wheel[ch].count = count;  /* 从count复制当前值，供后续处理。 */
            wheel[ch].moved = now;  /* 设置wheel[ch].moved，取值为当前控制拍。 */
        }
        if (now - wheel[ch].moved >= TURN_STALL_STOP_MS / CONTROL_PERIOD_MS) return 1;  /* 检查经过的节拍是否满足时间限制，返回1。 */
        wheel[ch].assist = now - wheel[ch].moved >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS;  /* 计算并保存助力。 */
    }
    if (wheel[ch].assist && sign * *goal < limit) {  /* 所列条件同时成立时。 */
        int16_t boosted = sign * *goal + TURN_ASSIST_STEP;  /* 计算并保存boosted。 */
        *goal = sign * (boosted > limit ? limit : boosted);  /* 按条件选择两个候选值之一，写入目标行程。 */
    }
    return 0;  /* 返回0。 */
}

/* 用前轮编码器估算前进路程，找出车身中排此刻经过的位置，当初被前排看到时的记录。
 * 返回指向记录的指针；
 * 返回 0 表示本拍没有可信的历史。 */
/* 返回值指向已有的前排历史记录，也可能为空。要匹配的是车身走过两排间距之前看到的线，因此停车和原地转向不能按普通前进更新位置历史。 */
static const front_record_t *front_at_middle(const sensor_t *front, path_motion_t motion)  /* 接口用途：按轮程查找中排此时经过的历史线位。 */
{
    static front_record_t path[PATH_SAMPLES];  /* 跨调用保留path[PATH_SAMPLES]。 */
    static unsigned count, next;  /* 跨调用保留有效项数、下一索引或候选值。 */
    static uint32_t travel, last_sample, last_frame, last_tick, prev_l, prev_r;  /* 跨调用保留累计轮程、上次采样值、上次帧、上次时刻、上拍左、上拍右。 */
    static uint8_t paused;  /* 跨调用保留paused。 */
    static uint32_t pause_tick;  /* 跨调用保留pause_tick。 */
    uint32_t frame = at8236_encoder_frame();  /* 读取有效反馈帧序号，写入帧。 */
    uint8_t fresh = frame != last_frame;  /* 计算并保存fresh。 */
    uint32_t dl = 0, dr = 0;  /* 计算并保存左轮行程增量。 */
    unsigned i;  /* 声明i。 */
    const front_record_t *best = 0;  /* 清零或复位最接近的历史点。 */
    uint32_t nearest = PAIR_COUNTS(12u) + 1u;  /* 计算并保存最小距离差。 */
    if (motion == PATH_RESET || g_control_ticks - last_tick > 300u / CONTROL_PERIOD_MS ||
        (paused && g_control_ticks - pause_tick >= TURN_TIMEOUT_TICKS)) {  /* 所列条件同时成立时。 */
        count = next = paused = 0;  /* 计算并保存有效项数。 */
        if (motion == PATH_RESET) { last_frame = frame; return 0; }  /* 运动等于PATH_RESET时，设置上次帧，取值为帧，返回0。 */
    }
    if (fresh) {  /* fresh非零时。 */
        uint32_t l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);  /* 计算并保存左。 */
        uint32_t r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);  /* 计算并保存右。 */
        dl = encoder_step(l, prev_l);  /* 计算跨计数器回绕的脉冲差，写入左轮行程增量。 */
        dr = encoder_step(r, prev_r);  /* 计算跨计数器回绕的脉冲差，写入右轮行程增量。 */
        prev_l = l;  /* 设置上拍左，取值为左。 */
        prev_r = r;  /* 设置上拍右，取值为右。 */
        last_frame = frame;  /* 设置上次帧，取值为帧。 */
        last_tick = g_control_ticks;  /* 设置上次时刻，取值为累计控制拍数。 */
        if (dl > PAIR_COUNTS(40u) || dr > PAIR_COUNTS(40u)) count = next = paused = 0;  /* 任一条件成立时，计算并保存有效项数。 */
    }
    if (motion == PATH_TURN) {  /* 运动等于PATH_TURN时。 */
        /* 原地旋转也有大量编码器脉冲。保留入弯记录，但冻结前进里程。 */
        if (count && !paused) {  /* 所列条件同时成立时。 */
            for (i = 0; i < count; i++) path[i].before_turn = 1;  /* 按初值、继续条件和步进依次处理各项。 */
            paused = 1;  /* 将paused置为1。 */
            pause_tick = g_control_ticks;  /* 设置pause_tick，取值为累计控制拍数。 */
        }
        return 0;  /* 返回0。 */
    }
    /* 横跨“旋转→前进”的首帧只用作新起点，不能算入直行距离。 */
    if (paused && !fresh) return 0;  /* 所列条件同时成立时，返回0。 */
    if (fresh) {  /* fresh非零时。 */
        if (!count) travel = 0;  /* 有效项数为零时，清零或复位累计轮程。 */
        else if (!paused) travel += dl + dr;  /* 前面分支未命中，paused为零时，累计轮程累加右侧增量。 */
        paused = 0;  /* 清零或复位paused。 */
        if (!count || travel - last_sample >= PAIR_COUNTS(4u)) {  /* 任一条件成立时。 */
            path[next].travel = last_sample = travel;  /* 计算并保存累计轮程。 */
            path[next].error = front->error;  /* 从front->error复制当前值，供后续处理。 */
            path[next].mask = front->raw;  /* 设置选出的支路线形，取值为探头位图。 */
            path[next].before_turn = 0;  /* 清零或复位path[next].before_turn。 */
            next = (next + 1u) % PATH_SAMPLES;  /* 取余，使索引或计数按周期回绕，写入下一索引或候选值。 */
            if (count < PATH_SAMPLES) count++;  /* 有效项数小于PATH_SAMPLES时，有效项数加一。 */
        }
    }
    /* 启动后先走满排距；找最接近当前中排位置的记录，拒绝大间隙。 */
    if (!count || travel - path[(next + PATH_SAMPLES - count) % PATH_SAMPLES].travel <
                  PAIR_COUNTS(SENSOR_ROW_GAP_MM)) return 0;  /* 任一条件成立时，返回0。 */
    for (i = 0; i < count; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        uint32_t distance = encoder_step(travel - path[i].travel, PAIR_COUNTS(SENSOR_ROW_GAP_MM));  /* 计算跨计数器回绕的脉冲差，写入距离。 */
        if (distance < nearest) { nearest = distance; best = &path[i]; }  /* 距离小于最小距离差时，设置最小距离差，取值为距离，计算并保存最接近的历史点。 */
    }
    if (best) {  /* 最接近的历史点非零时。 */
        uint8_t mask = best->mask;  /* 从best->mask复制当前值，供后续处理。 */
        uint8_t groups = mask & ~(mask << 1);  /* 左移到对应位再参与计算，写入各簇黑线的起始位。 */
        if (!groups || (groups & (groups-1u)) || mask == 15u || mask == 30u || mask == 31u)  /* 任一条件成立时。 */
            return 0;  /* 返回0。 */
        /* 转向时轮胎可能滑动，两排探头也横向交错半格。
         * 转向前的每一条记录只在中排实测与它相距不超过半格时才可采用。 */
        if (best->before_turn && (!mid_valid ||
            abs_i16(mid_error - best->error) > SENSOR_ERROR_SCALE / 2)) return 0;  /* 所列条件同时成立时，返回0。 */
    }
    return best;  /* 返回最接近的历史点。 */
}

/* front 是本拍选中的前线，past 是按路程找到的历史。
 * 函数同时给两个结果：返回值是横向位置，写入 *usable 的标志说明能否采用。
 * 只有 usable 为真时，位置 0 才可解释为居中。 */
static int16_t estimate_middle(const sensor_t *front, const front_record_t *past, uint8_t *usable)  /* 接口用途：结合两排读数估算底盘位置。 */
{
    static uint8_t anchored;  /* 跨调用保留anchored。 */
    static int16_t middle_anchor;  /* 跨调用保留middle_anchor。 */
    static uint32_t anchor_tick;  /* 跨调用保留anchor_tick。 */
    uint32_t age = g_control_ticks - anchor_tick;  /* 计算并保存经过时间。 */
    int16_t estimate;  /* 声明estimate。 */
    uint8_t bits = front->raw;  /* 设置本拍黑线位，取值为探头位图。 */
    /* 去掉低位零后，连续的一组1满足 bits & (bits+1) == 0。 */
    while (bits && !(bits & 1u)) bits >>= 1;  /* 条件为真就重复，条件失效后退出循环。 */
    if (!bits || front->active >= 4u || (bits & (bits + 1u))) anchored = 0;  /* 任一条件成立时，清零或复位anchored。 */
    else if (mid_valid) {  /* 前面分支未命中，中排线形有效标志非零时。 */
        middle_anchor = mid_error;  /* 设置middle_anchor，取值为中排横向偏差。 */
        anchor_tick = g_control_ticks;  /* 设置anchor_tick，取值为累计控制拍数。 */
        anchored = 1;  /* 将anchored置为1。 */
    }
    *usable = 1;  /* 将usable置为1。 */
    if (mid_valid) return mid_error;  /* 中排线形有效标志非零时，返回中排横向偏差。 */
    /* 中排看到两簇黑点时，按前排选中的线挑选较近的一簇。
     * 相邻的两个探头按簇中心计算；等距、全黑或前排不清晰时用短时估计。 */
    if (past && mid_mask && mid_mask != 15u &&
        (mid_mask & (mid_mask << 1) & (mid_mask << 2)) == 0u) {  /* 所列条件同时成立时。 */
        int16_t best = 0, nearest = 1000;  /* 计算并保存最接近的历史点。 */
        uint8_t i = 0, tied = 0;  /* 计算并保存i。 */
        while (i < 4u) {  /* 条件为真就重复，条件失效后退出循环。 */
            uint8_t first = i;  /* 设置first，取值为i。 */
            int16_t pos, distance;  /* 声明pos、距离。 */
            if (!(mid_mask & (1u << i))) { i++; continue; }  /* 按位检查指定信号，依据结果决定是否执行，i加一，跳过本轮剩余工作。 */
            while (i < 4u && (mid_mask & (1u << i))) i++;  /* 条件为真就重复，条件失效后退出循环。 */
            pos = 50 * (first + i - 1) - 150;  /* 计算并保存pos。 */
            distance = abs_i16(pos - past->error);  /* 取绝对值，比较偏差大小时忽略方向，写入距离。 */
            if (distance < nearest) { nearest = distance; best = pos; tied = 0; }  /* 距离小于最小距离差时，设置最小距离差，取值为距离，设置最接近的历史点，取值为pos，清零或复位tied。 */
            else if (distance == nearest) tied = 1;  /* 前面分支未命中，距离等于最小距离差时，将tied置为1。 */
        }
        if (!tied) return best;  /* tied为零时，返回最接近的历史点。 */
    }
    /* 车头正压线而底盘中部全白：按最近一次两排位置差判断偏斜方向。
     * 两排均居中后中排丢线，也可能只是黑线落在两内探头之间。 */
    if (anchored && age < MID_PREDICT_TICKS) {  /* 所列条件同时成立时。 */
        estimate = middle_anchor;  /* 设置estimate，取值为middle_anchor。 */
        return (int16_t)((int32_t)estimate * (int32_t)(MID_PREDICT_TICKS - age) /
                         (int32_t)MID_PREDICT_TICKS);  /* 按接口类型返回(estimate * (MID_PREDICT_TICKS - age) / MID_PREDICT_TICKS)。 */
    }
    anchored = 0;  /* 清零或复位anchored。 */
    *usable = 0;  /* 清零或复位usable。 */
    return 0;  /* 返回0。 */
}

/* 读这一大段时，沿一次 10 ms 控制周期往下看：先采两排探头与超声波，再决定谁控制轮子，最后计算、限幅并发送左右轮令。
 * 函数里的 static 局部变量会记住上一拍，普通局部变量每次调用重新计算。 */
/* 调度器用此时间戳给轮速命令与编码器查询留出不同的发送时隙。 */
static uint32_t avoid_command_tick;  /* 跨调用保留避障指令时刻。 */
static uint8_t finish_approach;  /* 跨调用保留终点接近。 */

/* 速度帧和查询帧共用USART1。避障期间错开发送，连续改速时也不能饿死查询。
 * S6等待舵机回正和编码器恢复时继续发查询，不能等车轮先动起来。 */
static uint8_t encoder_query_due(uint32_t now, uint32_t last_request)  /* 接口用途：判定是否到达下一次编码器查询时刻。 */
{
    uint8_t waiting = avoid_can_wait_encoder(g_car.avoid.state);  /* 检查当前阶段能否等待反馈，写入waiting。 */
    uint32_t since_request = now - last_request;  /* 计算并保存since_request。 */
    uint32_t retry_ms = (g_car.avoid.state == AVOID_INWARD || g_car.avoid.state == AVOID_LEFT) ? 200u : AVOID_ENCODER_TIMEOUT_MS;  /* 设置retry_ms，取值为按条件选择两个候选值之一。 */
    uint32_t interval = 100u;  /* 设置interval，取值为100u。 */
    if (g_car.track.phase == END_DRIVE || (finish_approach && g_car.avoid.state == AVOID_NORMAL)) interval = 20u;  /* 所列条件同时成立时，设置interval，取值为20u。 */
    else if (waiting && now - g_car.avoid.encoder_tick >= retry_ms / CONTROL_PERIOD_MS)  /* 前面分支未命中，所列条件同时成立时。 */
        /* 左转缺帧时错开电机保活和固定周期查询，给驱动板留出独立应答窗口。 */
        interval = g_car.avoid.state == AVOID_LEFT && (at8236_requests() & 1u) ? 110u : 70u;
    if (since_request < interval / CONTROL_PERIOD_MS) return 0;  /* 求出判断式，非零才执行分支，返回0。 */
    return !waiting || now != avoid_command_tick || since_request >= 130u / CONTROL_PERIOD_MS;  /* 检查等待状态、指令节拍和查询间隔来决定是否重发。 */
}


/* USART1 用 DMA 发送轮令。改变至少 2 个单位才重发，
 * 持续相同的指令每 100 ms 保活，停车总是优先。 */
static void send_wheel_command(int16_t left, int16_t right)  /* 接口用途：更新轮速，稳定时仅定期重发。 */
{
    static int16_t last_left, last_right;  /* 跨调用保留上次左、上次右。 */
    static uint32_t last_tick;  /* 跨调用保留上次时刻。 */
    static uint8_t sent;  /* 跨调用保留sent。 */
    int16_t delta_l = (int16_t)(left - last_left);  /* 计算并保存delta_l。 */
    int16_t delta_r = (int16_t)(right - last_right);  /* 计算并保存delta_r。 */

    /* 避障直接写串口，缓存还记着避障之前的轮令。交接前两拍重新同步。 */
    if (!sent || (g_car.avoid.handoff_guard && g_control_ticks - g_car.avoid.handoff_tick <= 1u) ||
        (left == right && last_left != last_right) ||  /* 回正即发，不能因为两轮各差1格多偏100 ms。 */
        (delta_l < 0 ? -delta_l : delta_l) >= 2 ||
        (delta_r < 0 ? -delta_r : delta_r) >= 2 ||
        (left == 0 && right == 0 && (last_left || last_right)) ||
        g_control_ticks - last_tick >= 100u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
        at8236_set_speed_all(left, right);  /* 向四轮下发同侧相同的闭环目标。 */
        last_left = left;  /* 设置上次左，取值为左侧轮速目标。 */
        last_right = right;  /* 设置上次右，取值为右侧轮速目标。 */
        last_tick = g_control_ticks;  /* 设置上次时刻，取值为累计控制拍数。 */
        sent = 1;  /* 将sent置为1。 */
    }
}

/* 均为每个10ms控制周期的指令增量。安全停车不经过斜坡。 */
static int16_t approach_command(int16_t current, int16_t goal, int16_t rise, int16_t fall)  /* 接口用途：按每拍升降幅度向目标靠近。 */
{
    if (goal > current + rise) return current + rise;  /* 求出判断式，非零才执行分支，本拍最多上升一个步长。 */
    if (goal < current - fall) return current - fall;  /* 求出判断式，非零才执行分支，本拍最多下降一个步长。 */
    return goal;  /* 返回目标行程。 */
}

/* 同一套规则用于左右两轮。direction 为 -1 表示左轮，+1 表示右轮。 */
static int16_t ramp_wheel(int16_t current, int16_t goal, int8_t direction,
                          int8_t corner, uint8_t branch, uint8_t rolling,
                          uint8_t road_side, uint8_t connector)  /* 接口用途：按内外轮和转弯方向平滑轮速。 */
{
    int16_t rise = OUTPUT_RAMP_ACCEL;  /* 设置上升沿，取值为OUTPUT_RAMP_ACCEL。 */
    int16_t fall = OUTPUT_RAMP_DECEL;  /* 设置下降沿，取值为OUTPUT_RAMP_DECEL。 */
    if (!corner && current >= 0 && goal == TRACK_REFERENCE_SPEED)
        rise = PACE_CRUISE_STEP;
    if (current < 0 && goal > 0) rise = rolling ? 18 : 12;  /* 所列条件同时成立时，设置上升沿，取值为按条件选择两个候选值之一。 */
    else if (corner) rise += 2;  /* 前面分支未命中，急弯锁定方向非零时，上升沿累加右侧增量。 */
    if (corner == direction && branch) fall = BRANCH_INNER_STEP;  /* 所列条件同时成立时，设置下降沿，取值为BRANCH_INNER_STEP。 */
    if (connector && !corner && current > TRACK_REFERENCE_SPEED) fall = 16;  /* 所列条件同时成立时，设置下降沿，取值为16。 */
    if (road_side & (direction < 0 ? 3u : 24u)) fall = connector ? 18 : 14;  /* 环岛后的直角弯加快内轮收速，其他路段保留原步长。 */
    return approach_command(current, goal, rise, fall);  /* 返回按每拍升降幅度向目标靠近。 */
}

/* 通过第二处分叉后，直路在圆弧右边。优先选相邻的中央和右二，
 * 其次取右二或最右。没有可靠轮程时用原来的中间三路策略。 */
static uint8_t tangent_line(uint8_t bits, uint8_t follow)
{
    if (follow && (bits & 24u)) {
        if ((bits & 12u) == 12u) return 12u;
        if (bits & 8u) return 8u;
        return 16u;
    }
    return bits & 14u;
}

/* 原始和滤波位图使用同一个分叉形状判据。左边有弧线、中央或右边有底边，
 * 两者之间有白点。若左三点粘在一起，须有最近80 ms的中央单线记录。 */
static uint8_t left_fork_shape(uint8_t bits, uint8_t center_age)
{
    uint8_t groups = bits & ~(bits << 1);  /* 每簇连续黑点只保留第一个。 */
    return (bits & 3u) && (bits & 28u) &&
           ((groups & (groups - 1u)) ||
            ((bits & 7u) == 7u && !(bits & 16u) && center_age < 8u));
}

/* 入环与出环分别累计最近五拍的证据。两拍连续或五拍中有三拍都算有效，
 * 但本拍仍须有目标方向的线，防止将历史分叉推迟到空白处才执行。 */
static uint8_t ring_fork_seen(uint8_t *history, uint8_t split, uint8_t visible)
{
    uint8_t remaining;
    *history = (uint8_t)(((*history << 1) | (split != 0)) & 31u);
    remaining = *history & (*history - 1u);  /* 去掉最低的一个 1，检查是否还剩至少两个 1。 */
    return visible && ((remaining & (remaining - 1u)) || (*history & 3u) == 3u);
}

/* 每次连续观察到同侧窄线，从首次观察的节拍计算附加半差速。
 * 中央见黑、空白、分叉、换边或中间跳过控制拍，都从零重新计时。 */
static int16_t line_turn_ramp(uint8_t front, uint32_t tick)  /* 接口用途：随偏差持续时间增加纠偏力度。 */
{
    static int8_t previous_side;  /* 跨调用保留上次侧向。 */
    static uint32_t started, last_tick;  /* 跨调用保留started、上次时刻。 */
    int8_t side = 0;  /* 清零或复位侧向。 */
    uint32_t age;  /* 声明经过时间。 */
    if (front && !(front & ~3u)) side = 1;  /* 所列条件同时成立时，将侧向置为1。 */
    if (front && !(front & ~24u)) side = -1;  /* 所列条件同时成立时，计算并保存侧向。 */
    if (!side || side != previous_side || tick - last_tick != 1u) started = tick;  /* 任一条件成立时，设置started，取值为节拍编号。 */
    previous_side = side;  /* 设置上次侧向，取值为侧向。 */
    last_tick = tick;  /* 设置上次时刻，取值为节拍编号。 */
    age = tick - started;  /* 计算并保存经过时间。 */
    if (age >= (LINE_TURN_RAMP_MAX * 1000u) / (CONTROL_PERIOD_MS * LINE_TURN_RAMP_PER_SEC))  /* 求出判断式，非零才执行分支。 */
        return side * (int16_t)LINE_TURN_RAMP_MAX;  /* 达到上限后只按转向方向给出最大修正。 */
    return side * (int16_t)(age * CONTROL_PERIOD_MS * LINE_TURN_RAMP_PER_SEC / 1000u);  /* 按持续毫秒数线性增加修正量，并用方向符号区分左右。 */
}

/* 用距离逐步降低车速上限。46至36 cm先从115降到95，36至22 cm继续降到65。
 * 只使用正前方回波，测距中断、绕行和紧急制动由各自的保护条件接管。 */
static uint16_t approach_speed_limit(uint8_t cm)
{
    if (cm >= PACE_APPROACH_CM + 10u) return PACE_ROAD_MM_S;
    if (cm > PACE_APPROACH_CM)
        return PACE_APPROACH_MM_S + (PACE_ROAD_MM_S - PACE_APPROACH_MM_S) *
            (cm - PACE_APPROACH_CM) / 10u;
    if (cm <= OBSTACLE_STOP_CM) return PACE_CONFIRM_MM_S;
    return PACE_CONFIRM_MM_S + (PACE_APPROACH_MM_S - PACE_CONFIRM_MM_S) * (cm - OBSTACLE_STOP_CM) /
                 (PACE_APPROACH_CM - OBSTACLE_STOP_CM);
}

static void control_step(void)  /* 接口用途：执行一次10毫秒控制，采样后决定轮速。 */
{
    static uint8_t missing = 0, fault = 0;  /* 计算并保存丢线标志。 */
    /* 回线后只在内侧窄线短时平滑左右轮。急弯、丢线保护和新障碍优先。 */
    enum { JOIN_SIDE_SPEED = 215 };  /* 内侧单路纠偏时的平均轮令目标。 */
    /* 车速标定很高时，直接用原有道路限速曲线，避免出口来不及对线。 */
    uint8_t ramp_room = g_car.pace.gain_milli * JOIN_SIDE_SPEED <= PACE_ROAD_MM_S * 1000u;
    static uint8_t join_ticks;
    static int16_t join_trim;  /* 以车速的千分数记录交接时还需保留的差速。 */
    static uint32_t join_start;
    static uint8_t shown_avoid;
    static uint8_t previous_stop = 1; /* 急弯回正时两轮可以瞬间为零，仍属于循迹 */
    static uint8_t shown_fault = 0;  /* 清零或复位已显示的故障。 */
    const char *ring_event = 0;  /* 清零或复位OLED路线提示。 */
    static uint8_t found_count = 0, was_running = 0;  /* 计算并保存found_count。 */
    static uint32_t connector_seen_tick;  /* 出岛后普通弯最近一次窄线证据。 */
    static uint8_t connector_probe;  /* 最近单探头命中位，0表示没有可信记录。 */
    static uint32_t missing_since = 0;  /* 清零或复位开始丢线的节拍。 */
    static uint8_t wide = 0;  /* 清零或复位宽黑区标志。 */
    static int8_t corner = 0, corner_candidate = 0;  /* 计算并保存急弯锁定方向。 */
    enum { ROAD_DIFF_PERCENT = 155 };  /* 指定编译期使用的常数值。 */
    static uint8_t corner_count = 0, corner_center = 0;  /* 计算并保存连续急弯证据。 */
    static uint32_t corner_since = 0;  /* 清零或复位开始急弯的节拍。 */
    static uint8_t gap_memory_valid;  /* 跨调用保留gap_memory_valid。 */
    static uint32_t gap_line_tick;  /* 跨调用保留间隙黑线时刻。 */
    static uint16_t turn_white_ticks; /* 仅累计本次急转中连续全白的时间。 */
    static uint8_t inner_votes;  /* 跨调用保留内侧确认票数。 */
    static int8_t inner_side;  /* 跨调用保留内侧侧向。 */
    static uint8_t monitored_turn;  /* 跨调用保留monitored_turn。 */
    uint8_t previous_turn = monitored_turn;  /* 设置上次转向，取值为monitored_turn。 */
    static uint8_t centered_ticks = 0, speed_ticks = 0;  /* 计算并保存居中确认拍数。 */
    uint8_t inner_speed;  /* 声明内侧速度。 */
    static int16_t arc_steer = 0; /* 普通圆弧使用的差速，单位为最终轮速单位 */
    static int16_t curve_memory = 0; /* 带8位小数的环内半差速偏置 */
    int8_t candidate;  /* 声明候选线位。 */
    static int16_t last_steer = 0, output_left = 0, output_right = 0;  /* 计算并保存上次转向修正。 */
    int16_t middle_position;  /* 声明估算的底盘横向偏差。 */
    uint8_t middle_usable;  /* 声明中排可用标志。 */
    const front_record_t *past;  /* 声明past。 */
    path_motion_t motion;  /* 声明运动。 */
    static int8_t direction = 0;  /* 清零或复位最近纠偏方向。 */
    uint32_t elapsed = 0;  /* 清零或复位已用时间。 */
    int16_t base = 0, steer = 0, left, right, magnitude, target;  /* 计算并保存左右轮平均速度目标。 */
    int16_t previous_left = output_left, previous_right = output_right;  /* 计算并保存上拍左轮指令。 */
    uint8_t stop = 0, hold_output = 0;  /* 计算并保存停轮请求。 */
    static uint8_t exit_guard = 0;  /* 清零或复位出弯防误判保护。 */
    static uint32_t exit_tick = 0;  /* 清零或复位出口时刻。 */
    uint8_t follow_center = 0;  /* 清零或复位follow_center。 */
    uint8_t direct_steer = 0;  /* 清零或复位direct_steer。 */
    uint8_t tangent_guard = 0;  /* 清零或复位切点防回卷保护。 */
    enum { ZONE_CRUISE, ZONE_CORNER, ZONE_JUNCTION, ZONE_RING, ZONE_FINISH };  /* 按书写顺序给各阶段编号，首项默认从零开始。 */
    static uint8_t previous_zone;  /* 跨调用保留previous_zone。 */
    uint8_t zone;  /* 声明当前轮速控制区域。 */
    uint8_t ordinary_arc = 0, road_curve = 0, rolling_corner = 0;  /* 计算并保存ordinary_arc。 */
    uint8_t connector_trim = 0;  /* 连接段方向补偿是否可用。 */
    uint8_t small_loop = 0;  /* 交叉小圈单独计算半差速，平均速度仍遵守全程上限。 */
    static uint8_t loop_tail;  /* 跨调用保留等待真实小圈出口标志。 */
    static uint32_t bend_tick;  /* 跨调用保留bend_tick。 */
    static int16_t bend_trim;  /* 跨调用保留短时保留的弯道差速。 */
    static uint32_t last_exit_fork_mm;  /* 跨调用保留上次出口分叉毫米。 */
    static uint32_t handoff_mm, handoff_tick;  /* 跨调用保留交接毫米、交接时刻。 */
    static uint8_t filter_old_entry;  /* 跨调用保留filter_old_entry。 */
    static uint32_t connector_start, connector_motion_mm, connector_motion_tick;  /* 跨调用保留连接段起点、连接段运动毫米、连接段运动时刻。 */
    /* 下圆和上交点之间有直道。只有真实走过稳定单线才开放下一个交点。 */
    static uint8_t connector_line_ticks, connector_line_seen;  /* 跨调用保留连接段黑线拍数、连接段黑线已检测标志。 */
    static uint8_t obstacle_nearby;  /* 跨调用保留近期近障标志。 */
    static uint32_t obstacle_seen;  /* 跨调用保留obstacle_seen。 */
    uint8_t on_loop = 0;  /* 清零或复位下环循迹标志。 */
    static uint8_t wide_clear, branch_lock, left_old_line;  /* 跨调用保留宽线离开确认、分叉转向锁定、左原始黑线。 */
    static uint8_t crossing, crossing_armed = 1, clear_count;  /* 计算并保存允许计入下一路口。 */
    static uint32_t crossing_start;  /* 跨调用保留本次穿越起始拍。 */
    static uint8_t crossed_straight_ticks;  /* 跨调用保留crossed_straight_ticks。 */
    static uint8_t entry_centered;  /* 跨调用保留入口居中确认。 */
    static uint8_t leaving_loop, exit_centered, exit_side_ticks;  /* 跨调用保留出环对正阶段、出口对正累计拍数、出口侧向拍数。 */
    static uint8_t exit_front_centered;  /* 跨调用保留出口前排居中确认。 */
    static int8_t exit_side;  /* 跨调用保留出口侧向。 */
    static int16_t exit_last_offset, lower_exit_steer;  /* 跨调用保留出口上次偏移量、下环出口转向量。 */
    static int8_t exit_heading_side;  /* 跨调用保留出口航向侧向。 */
    static uint8_t exit_heading_votes;  /* 跨调用保留出口航向确认票数。 */
    static uint32_t exit_line_tick;  /* 跨调用保留出口黑线时刻。 */
    static uint8_t exit_front_blank_ticks;  /* 跨调用保留exit_front_blank_ticks。 */
    static uint8_t exit_seek_ticks, exit_seek_center;  /* 跨调用保留exit_seek_ticks、exit_seek_center。 */
    /* 固定赛道，从左端出发：起点十字、下圆入口/出口、上环交点两次、
     * 返回起点十字、终点块。每次横线通过后仍需重新看到中心才重新使能。 */
    /* 九个名称按赛道行驶顺序排列。
     * IN 和 OUT 表示当前等待的入口或出口，例如进入上环后等待出环，所以 route 取 UPPER_OUT。
     * route++ 是推进赛道阶段，不表示小车已转过某个角度。 */
    enum { START_X, LOWER_FIRST, LOWER_CLEAR, LOWER_IN, LOWER_OUT, UPPER_IN, UPPER_OUT, RETURN_X, FINISH_BLOCK };  /* 按书写顺序给各阶段编号，首项默认从零开始。 */
    static uint32_t junction_origin_mm;  /* 跨调用保留junction_origin_mm。 */
    static uint8_t route = START_X;  /* 设置当前赛道路段，取值为起点后的十字。 */
    static uint8_t departed_ticks, sweep_bits, final_display;  /* 跨调用保留离开上个路口的窄线拍数、短时扫过的探头集合、final_display。 */
    static uint32_t sweep_start;  /* 跨调用保留扫掠起点。 */
    uint8_t transverse = 0;  /* 清零或复位横线确认标志。 */
    static uint8_t tangent_ticks, tangent_history;
    static uint8_t fork_motion_hold;    /* 最近有实测里程时，一帧重复值不允许退回纯光电判据。 */
    static uint32_t first_fork_mm;       /* 入口第一个分叉的里程，抑制同一片胶带重复计数。 */
    static uint8_t exit_branch;          /* 出口已确认后，保留右侧直线这条支路。 */
    static uint8_t entry_edge;       /* 记录第一个分叉处，外探头和中央探头相邻几拍的扫线顺序。 */
    enum { SWEEP_NONE, SWEEP_MIXED, SWEEP_CLEAN }; /* 没有扫线、与原弧重叠、清晰扫线。 */
    static uint8_t rear_shape;     /* 记录上一次可信位图，短暂落在两探头之间时保留。 */
    static uint8_t rear_swept;     /* 弱证据需要额外的轮程确认，不能单独决定出环。 */
    static uint8_t loop_entered, loop_clear, loop_exit_armed;  /* 跨调用保留loop_entered、环形段离开确认、loop_exit_armed。 */
    enum { WAIT_REAR_FORK, CLEAR_REAR_FORK, WAIT_FRONT_FORK };  /* 见后方岔口、离开它、等前方出口。 */
    static uint8_t fork_phase, fork_clear_ticks;  /* 跨调用保留分叉阶段、分叉离开确认拍数。 */
    static uint32_t rear_fork_mm;   /* 后方交点的轮程，用于分开两次扫线。 */
    static uint8_t rear_arc_seen;  /* 跨调用保留rear_arc_seen。 */
    static uint8_t rear_right_ticks;  /* 孤立右侧信号与随后短白的连续拍数。 */
    uint8_t rear_arc_hold = 0;  /* 只在本拍维持左弧。 */
    static uint8_t ring_noise_hold;  /* 跨调用保留ring_noise_hold。 */
    static uint8_t near_lower_tangent; /* 左右轮行程接近一整圈。仍须看见实际出口。 */
    static uint8_t entry_crossed_center, opposite_ticks;  /* 入环强转期间记录是否已经扫过中央。 */
    static uint8_t branch_turn_ticks;  /* 跨调用保留分支转向拍数。 */
    static uint32_t lower_entry_tick, lower_entry_frame;  /* 跨调用保留下环入口时刻、下环入口帧。 */
    /* 在入环时保存左右前轮计数。两侧位移差约等于轮距乘转角。
     * distance_mm 只累计左前轮的绝对轮程，用于分叉间隔和单轮退路。 */
    static uint32_t lower_entry_mm, lower_entry_outer, lower_entry_inner;  /* 跨调用保留下环入口毫米、下环入口外侧、下环入口内侧。 */
    uint8_t committing;  /* 声明committing。 */
    uint8_t mask, fork, cross_pattern, inner_entry;  /* 声明选出的支路线形、分叉线形、横向交叉证据、内侧入环证据。 */
    uint8_t leaving_entry = 0;
    static uint8_t junction_slow_ticks, junction_votes, entry_votes;  /* 跨调用保留junction_slow_ticks、junction_votes、入口确认票数。 */
    static uint8_t exit_fork_votes;  /* 跨调用保留出口分叉确认票数。 */
    uint8_t exit_fork_seen = 0;  /* 清零或复位出口分叉已检测标志。 */
    static uint32_t consumed_x;  /* 跨调用保留主循环已处理的交点序号。 */
    uint8_t diagonal_cross = 0;  /* 清零或复位diagonal_cross。 */
    static uint8_t left_wide_history, right_wide_history;  /* 跨调用保留左宽线历史记录、右宽线历史记录。 */
    uint8_t junction;  /* 声明junction。 */
    run_state_t state;  /* 声明运行阶段。 */

    uint8_t sampled_mask = sensor_sample();  /* 同时获取前排并更新中排滤波，写入选线前五路位图。 */
    uint8_t physical_mask = sampled_mask;  /* 设置前排滤波后的黑线位图，取值为选线前五路位图。 */
    uint8_t groups, split_left, single_line;  /* 声明各簇黑线的起始位、split_left、单簇窄线标志。 */
    static uint8_t front_center_age = 255u;  /* 设置前排中央位置经过时间，取值为255u。 */
    static uint8_t last_front_raw;  /* 跨调用保留上次前排原始值。 */
    static uint32_t stop_sent_tick;  /* 跨调用保留stop_sent_tick。 */
    uint8_t center_to_black = last_front_raw == 4u &&
        (front_sample_now == 31u || lower_black_tick == g_control_ticks);  /* 只接受从中央窄线进入的短脉冲。 */
    static uint8_t approach_ticks;  /* 跨调用保留接近拍数。 */
    uint8_t hold_return = 0, return_ready = 0;  /* 计算并保存返程过横线时保持航向。 */
    uint8_t fork_preview = 0;  /* 只平滑轮速，不改变分叉计票或路线阶段。 */
    pace_mode_t pace_mode = PACE_STANDARD;  /* 默认直接执行安全轮令，正常行驶再套用低速限制。 */
    static uint8_t approach_cm;  /* 最近一次可信的正前方读数，只在靠近阶段用于分段收速。 */
    static uint8_t approach_object, object_age;  /* 保持正前方最近的测距，避免回波之间反复加速。 */
    int16_t echo;  /* 声明前方回波距离。 */


    static uint32_t finish_l, finish_r, finish_tick, progress_tick, last_common;  /* 跨调用保留停车段左轮计数起点、停车段右轮计数起点、停车段起始拍、progress_tick、last_common。 */
    static uint32_t frame_seen, frame_tick, edge_tick, origin_tick, origin_frame;  /* 跨调用保留帧已检测标志、帧时刻、edge_tick、起始位置时刻、起始位置帧。 */
    static uint32_t before_l, before_r;  /* 跨调用保留压线前左轮脉冲、压线前右轮脉冲。 */
    static uint8_t origin_pending, stop_retries;  /* 跨调用保留起始位置待处理、stop_retries。 */
    static int16_t pass_speed;  /* 跨调用保留pass_speed。 */
    static uint8_t end_ready, narrow_count, wide_count;  /* 跨调用保留允许识别终点黑块、重新接上窄线的次数、终点宽黑确认次数。 */
    static uint32_t narrow_origin;  /* 跨调用保留窄线起始位置。 */
    static int16_t parking_speed;  /* 进入终点块时承接上一次真正下发的前进指令。 */
    static int16_t parking_yaw, parking_trim;  /* 跨调用保留入区前车头偏角估计、停车差速补偿量。 */
    static uint8_t yaw_age;  /* 跨调用保留yaw_age。 */
    uint8_t block_seen = 0;  /* 清零或复位黑块已检测标志。 */
    last_front_raw = front_sample_now;  /* 设置上次前排原始值，取值为本拍未经滤波的五路读数。 */
    if (g_car.track.phase == END_STOPPED) {  /* 停车阶段等于停车锁定时。 */
        if (g_control_ticks - stop_sent_tick >= (stop_retries ? 20u : 100u) / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            if (stop_retries) stop_retries--;  /* stop_retries非零时，stop_retries减一。 */
            at8236_set_speed_all(0, 0);  /* 向四轮下发同侧相同的闭环目标。 */
            stop_sent_tick = g_control_ticks;  /* 设置stop_sent_tick，取值为累计控制拍数。 */
        }
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    pace_sample(&g_car.pace, g_control_ticks, at8236_encoder_frame(),
                (uint32_t)at8236_encoder_total(AT8236_CH_FL),
                (uint32_t)at8236_encoder_total(AT8236_CH_FR));  /* 按新的编码器帧更新轮速系数。 */
    /* 尚未完成速度标定，也要在有直行证据时留存两轮的编码器正方向。 */
    if (g_car.avoid.state == AVOID_NORMAL && g_car.pace.forward_l && g_car.pace.forward_r) {
        g_car.avoid.forward_l = g_car.pace.forward_l;
        g_car.avoid.forward_r = g_car.pace.forward_r;
    }
    echo = ultrasonic_poll(g_control_ticks);  /* 取出新回波或启动下一次测距，写入前方回波距离。 */
    servo_scan_step(g_control_ticks, echo); /* 停车扫描状态机，非阻塞 */
    {
        /* 行驶中右侧雷达：默认已关闭（SERVO_RADAR_ENABLE=0）。 */
        uint8_t radar_allow = (uint8_t)(g_car.track.state == RUN_LINEFOLLOW &&
            g_car.avoid.state == AVOID_NORMAL &&
            !g_car.avoid.ahead && !obstacle_nearby && !servo_scan_active() &&
            (ultrasonic_get_distance_cm() == 0u ||
             ultrasonic_get_distance_cm() >= SERVO_RADAR_MIN_CLEAR_CM));  /* 计算并保存radar_allow。 */
        servo_radar_step(g_control_ticks, echo, radar_allow);  /* 控制舵机 servo_radar_step。 */
    }
    /* 绕障扫掠：从标定的正前角向右分步扫描，整趟结果交给避障。 */
    int16_t sweep_side = servo_sweep_step(g_control_ticks, echo);
    {
        int16_t sweep_min;  /* 声明扫掠最小。 */
        uint8_t sweep_deg;  /* 声明扫掠角度。 */
        if (servo_sweep_take_cycle(&sweep_min, &sweep_deg)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
            g_car.avoid.sweep_cycle_min_cm = sweep_min;  /* 设置g_car.avoid.sweep_cycle_min_cm，取值为扫掠最小。 */
            /* 到达右端后才计一次完整右扫。返回正前的半程不重复计净空。 */
            g_car.avoid.sweep_cycle_done = servo_get_angle() == SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG;  /* 计算并保存g_car.avoid.sweep_cycle_done。 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
            bluetooth_report_sweep(sweep_min, sweep_deg);  /* 处理调试串口 bluetooth_report_sweep。 */
#endif  /* 结束条件编译范围。 */
        }
    }
    /* 只有扫描/扫掠/雷达真正占用舵机时才丢弃回波；单纯切角稳定
     * 不再让车盲开，否则会出现 CM 有变化但避障 ST 一直为 0。 */
    uint8_t servo_busy = (uint8_t)(servo_scan_active() || servo_sweep_active() ||
                                   servo_radar_active());  /* 计算并保存舵机正在扫描。 */
    {
        int16_t side_echo = servo_sweep_active() ? sweep_side : echo;  /* 按条件选择两个候选值之一，写入侧向回波。 */
        g_car.avoid.side_cm = -1;  /* 计算并保存侧向厘米。 */
        if ((g_car.avoid.state == AVOID_PARALLEL || g_car.avoid.state == AVOID_BYPASS) &&
            (servo_sweep_active() || servo_side_ready()))  /* 所列条件同时成立时。 */
        {
            g_car.avoid.side_cm = side_echo;
        }
        if (servo_busy || !servo_at_front()) echo = -1;  /* 任一条件成立时，计算并保存前方回波距离。 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
        /* 绕障平行/越障段向右看障碍时，把侧向距离上报便于观察。 */
        if (servo_busy && side_echo > 0 &&
            (g_car.avoid.state == AVOID_PARALLEL || g_car.avoid.state == AVOID_BYPASS)) {  /* 所列条件同时成立时。 */
            static uint32_t side_report_tick;  /* 跨调用保留side_report_tick。 */
            if (g_control_ticks - side_report_tick >= 200u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
                side_report_tick = g_control_ticks;  /* 设置side_report_tick，取值为累计控制拍数。 */
                bluetooth_report_side(side_echo);  /* 处理调试串口 bluetooth_report_side。 */
            }
        }
#else  /* 编译另一种配置。 */
        (void)side_echo;  /* 显式忽略该值，保留同一调用接口。 */
#endif  /* 结束条件编译范围。 */
    }
    /* 正常循迹时手动把舵机转离正前会自动回正；绕障的右侧观望不受影响。 */
    if (g_car.track.state == RUN_LINEFOLLOW && g_car.avoid.state == AVOID_NORMAL &&
        !servo_radar_active() && !servo_scan_active() && !servo_at_front())  /* 所列条件同时成立时。 */
        servo_set_angle(SERVO_FRONT_DEG);  /* 设置舵机目标角。 */

    uint8_t rejoining = g_car.avoid.handoff_guard == AVOID_GAP_GUARD &&
        g_control_ticks - g_car.avoid.handoff_tick < AVOID_HANDOFF_MS / CONTROL_PERIOD_MS;  /* 计算并保存避障交接保护标志。 */
    if (servo_busy) {  /* 舵机正在扫描非零时。 */
        /* 扫描/雷达/扫掠时的距离不代表前方障碍，不能污染障碍记忆。 */
        obstacle_nearby = 0;  /* 清零或复位近期近障标志。 */
        obstacle_seen = g_control_ticks;  /* 设置obstacle_seen，取值为累计控制拍数。 */
    } else if (echo > 0 && echo <= (int16_t)OBSTACLE_STOP_CM) {  /* 前面分支未命中，所列条件同时成立时。 */
        obstacle_nearby = 1;  /* 将近期近障标志置为1。 */
        obstacle_seen = g_control_ticks;  /* 设置obstacle_seen，取值为累计控制拍数。 */

    } else if (g_control_ticks - obstacle_seen > 1500u / CONTROL_PERIOD_MS)  /* 前面分支未命中，检查经过的节拍是否满足时间限制。 */
        obstacle_nearby = 0;  /* 清零或复位近期近障标志。 */
    /* 这里只提前收速。22 cm 确认绕障与近距制动仍由原避障程序负责。 */
    if (echo > 0 && echo <= (int16_t)AVOID_AHEAD_CM) {
        approach_cm = (uint8_t)echo;  /* 两次回波之间不因暂时没有新读数而反复给油。 */
        approach_object = echo <= (int16_t)PACE_APPROACH_CM ? 2u : 1u;  /* 在触发绕障前先平稳降速。 */
        object_age = 0u;  /* 只用新回波刷新，侧扫数据不能触发此条件。 */
    } else if (approach_object && ++object_age >= 280u / CONTROL_PERIOD_MS)
        approach_object = 0u;  /* 对偶发的无回波留出四个测距周期。 */
    monitored_turn = 0;  /* 清零或复位monitored_turn。 */
    odom_update(&g_car.odom, at8236_encoder_total(AT8236_CH_FL));  /* 把新增编码器脉冲换算为里程。 */
    odom_tick(&g_car.odom);  /* 将累计时间增加一个控制周期。 */
    /* 最后十字后提前提高编码器查询频率。只在完整累计帧到达时更新时间。 */
    finish_approach = route == FINISH_BLOCK && !fault && g_car.track.phase == END_WAIT;  /* 计算并保存终点接近。 */
    if (frame_seen != at8236_encoder_frame()) {  /* 求出判断式，非零才执行分支。 */
        /* pace_sample 已取到同一帧的左右编码器值。只在新帧到达时统计，
         * 避障、跨路口、最后驶入终点块都在此处，停车锁定后不再累计。 */
        odom_trip_sample(&g_car.odom, g_car.pace.prev_l, g_car.pace.prev_r,
                         g_car.pace.forward_l, g_car.pace.forward_r, g_car.pace.started,
                         (uint8_t)((int32_t)g_car.pace.left * g_car.pace.right < 0));
        frame_seen = at8236_encoder_frame();  /* 读取有效反馈帧序号，写入帧已检测标志。 */
        frame_tick = g_control_ticks;  /* 设置帧时刻，取值为累计控制拍数。 */
    }
    /* 同一横线的尾缘可能重复全黑。先连续见到中央附近的窄线，
     * 有行程时约15mm即可离开十字；编码器更新慢时用100ms兜底。 */
    if (route == FINISH_BLOCK && !fault && g_car.avoid.state == AVOID_NORMAL && !rejoining) {  /* 所列条件同时成立时。 */
        uint8_t f = front_sample_now;  /* 设置f，取值为本拍未经滤波的五路读数。 */
        uint8_t white = 31u ^ f;  /* 计算并保存white。 */
        /* 前排相对中排更靠右见线，表示车头左偏。只使用入区前的窄线，
         * 不让停止区自身的宽黑块改变目标航向。 */
        if (g_car.track.phase == END_WAIT && mid_valid &&
            (f==2u || f==4u || f==6u || f==8u || f==12u)) {  /* 所列条件同时成立时。 */
            int16_t front = f==2u ? -100 : f==8u ? 100 : f==6u ? -50 : f==12u ? 50 : 0;  /* 设置前排，取值为按条件选择两个候选值之一。 */
            parking_yaw = (3*parking_yaw + front - mid_error)/4;  /* 计算并保存入区前车头偏角估计。 */
            yaw_age = 0;  /* 清零或复位yaw_age。 */
        } else if (yaw_age < 10u) yaw_age++;  /* 前面分支未命中，yaw_age小于10u时，yaw_age加一。 */
        else if (g_car.track.phase == END_WAIT) parking_yaw = 0;  /* 前面分支未命中，停车阶段等于等待终点时，清零或复位入区前车头偏角估计。 */
        if (!end_ready) {  /* 允许识别终点黑块为零时。 */
            if (f==2u || f==4u || f==6u || f==8u || f==12u) {  /* 任一条件成立时。 */
                if (!narrow_count) narrow_origin = g_car.odom.distance_mm;  /* 重新接上窄线的次数为零时，设置窄线起始位置，取值为距离毫米。 */
                narrow_count++;  /* 重新接上窄线的次数加一。 */
                if (narrow_count >= 5u && (g_car.odom.distance_mm - narrow_origin >= 15u ||
                    narrow_count * CONTROL_PERIOD_MS >= 100u)) {  /* 所列条件同时成立时。 */
                    end_ready = 1;  /* 将允许识别终点黑块置为1。 */
                    missing = corner = wide = exit_guard = 0;  /* 计算并保存丢线标志。 */
                    arc_steer = last_steer = curve_memory = 0;  /* 计算并保存平滑后的弧线转向量。 */
                    pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
                }
            } else narrow_count = 0;  /* 前面分支未命中，清零或复位重新接上窄线的次数。 */
        } else {  /* 前面分支未命中。 */
            /* 新黑块允许斜着进入。全黑当拍确认，漏一路则连续两拍确认。 */
            if (!(white & (white-1u))) {  /* 按位检查指定信号，依据结果决定是否执行。 */
                /* 斜入时以首次四路见黑为前缘，第二拍只负责确认。 */
                if (!wide_count && g_car.track.phase == END_WAIT) {  /* 所列条件同时成立时。 */
                    finish_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);  /* 计算并保存停车段左轮计数起点。 */
                    finish_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);  /* 计算并保存停车段右轮计数起点。 */
                    edge_tick = g_control_ticks;  /* 设置edge_tick，取值为累计控制拍数。 */
                    origin_tick = frame_tick;  /* 设置起始位置时刻，取值为帧时刻。 */
                    origin_frame = frame_seen;  /* 设置起始位置帧，取值为帧已检测标志。 */
                }
                if (wide_count < 2u) wide_count++;  /* 终点宽黑确认次数小于2u时，终点宽黑确认次数加一。 */
                block_seen = f == 31u || wide_count >= 2u;  /* 计算并保存黑块已检测标志。 */
            } else wide_count = 0;  /* 前面分支未命中，清零或复位终点宽黑确认次数。 */
        }
    } else narrow_count = wide_count = 0;  /* 前面分支未命中，计算并保存重新接上窄线的次数。 */
    /* 只在通过最后十字、重新接上窄线后识别停止区。 */
    if (block_seen && g_car.track.phase == END_WAIT && g_car.track.state == RUN_LINEFOLLOW) {  /* 所列条件同时成立时。 */
        g_car.track.phase = END_DRIVE;  /* 设置停车阶段，取值为终点定位。 */
        finish_tick = progress_tick = g_control_ticks;  /* 计算并保存停车段起始拍。 */
        before_l = before_r = 0;  /* 计算并保存压线前左轮脉冲。 */
        origin_pending = origin_tick != edge_tick;  /* 计算并保存起始位置待处理。 */
        finish_approach = 0;  /* 清零或复位终点接近。 */
        last_common = 0;  /* 清零或复位last_common。 */
        parking_speed = (g_car.pace.left + g_car.pace.right) / 2;
        parking_trim = 0;  /* 清零或复位停车差速补偿量。 */
        if (abs_i16(parking_yaw)<25) parking_yaw=0;  /* 求出判断式，非零才执行分支，清零或复位入区前车头偏角估计。 */
        if (parking_yaw>50) parking_yaw=50;  /* 入区前车头偏角估计超过50时，设置入区前车头偏角估计，取值为50。 */
        if (parking_yaw< -50) parking_yaw=-50;  /* 求出判断式，非零才执行分支，计算并保存入区前车头偏角估计。 */
    }
    if (g_car.track.phase == END_DRIVE) {  /* 停车阶段等于终点定位时。 */
        uint32_t dl = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FL), finish_l);  /* 计算跨计数器回绕的脉冲差，写入左轮行程增量。 */
        uint32_t dr = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), finish_r);  /* 计算跨计数器回绕的脉冲差，写入右轮行程增量。 */
        uint32_t pair, common;  /* 声明pair、common。 */
        uint8_t reached;  /* 声明到达目标距离标志。 */
        /* 用黑块前后的两帧估计触发前已走的脉冲，兼容反向计数和回绕。 */
        if (origin_pending && frame_seen != origin_frame && frame_tick != origin_tick) {  /* 所列条件同时成立时。 */
            uint32_t age = edge_tick - origin_tick;  /* 计算并保存经过时间。 */
            uint32_t span = frame_tick - origin_tick;  /* 计算并保存span。 */
            if (age <= span && span <= 150u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                before_l = dl * age / span;  /* 计算并保存压线前左轮脉冲。 */
                before_r = dr * age / span;  /* 计算并保存压线前右轮脉冲。 */
                origin_pending = 0;  /* 清零或复位起始位置待处理。 */
            }
        }
        dl = dl > before_l ? dl - before_l : 0;  /* 设置左轮行程增量，取值为按条件选择两个候选值之一。 */
        dr = dr > before_r ? dr - before_r : 0;  /* 设置右轮行程增量，取值为按条件选择两个候选值之一。 */
        pair = dl + dr;  /* 计算并保存pair。 */
        reached = !origin_pending && pair >= PAIR_COUNTS(FINISH_RUN_MM) && dl && dr;  /* 计算并保存到达目标距离标志。 */
        /* 用较慢一侧检查进展，避免单轮空转时另一侧一直不动。 */
        common = dl < dr ? dl : dr;  /* 设置common，取值为按条件选择两个候选值之一。 */
        if (common > last_common) { last_common = common; progress_tick = g_control_ticks; }  /* common超过last_common时，设置last_common，取值为common，设置progress_tick，取值为累计控制拍数。 */
        /* 低速接近目标，前方近障、编码器停更或超时都禁止继续盲走。 */
        if (!reached && !obstacle_nearby &&
            g_control_ticks - frame_tick < 150u / CONTROL_PERIOD_MS &&
            (!origin_pending || g_control_ticks - origin_tick < 150u / CONTROL_PERIOD_MS) &&
            g_control_ticks - progress_tick < AVOID_ENCODER_TIMEOUT_MS / CONTROL_PERIOD_MS &&
            g_control_ticks - finish_tick < 3000u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
            int16_t approach = BASE_SPEED_ALIGN;  /* 设置接近，取值为BASE_SPEED_ALIGN。 */
            /* 误差100约15mm。由轮距和两排间距估计所需左右轮程差，
             * 上限约9mm。右轮超前时加快左轮，平均指令保持130。 */
            int32_t goal = (int32_t)parking_yaw * 15 * (int32_t)AVOID_TRACK_MM *
                (int32_t)ENCODER_COUNTS_PER_WHEEL_REV /
                (100 * (int32_t)SENSOR_ROW_GAP_MM * (int32_t)WHEEL_CIRCUMFERENCE_MM_Q);  /* 计算并保存目标行程。 */
            int32_t error = goal + (int32_t)dr - (int32_t)dl;  /* 计算并保存偏差。 */
            int16_t trim = (int16_t)(error > 80 ? 16 : error < -80 ? -16 : error / 5);  /* 按条件选择两个候选值之一，写入微调量。 */
            /* 低速底盘按原令走满100 mm时可能接近3秒超时。只在定位前段
             * 补偿到约75 mm/s，最后30 mm恢复原轮令以保留原车刹停手感。
             * 软件不改变停车门槛，也绝不因倒计时到期而声称到达终点。 */
            if (g_car.pace.gain_milli && g_car.pace.valid_motion &&
                pair + PAIR_COUNTS(30u) < PAIR_COUNTS(FINISH_RUN_MM)) {
                uint32_t target_cmd = 75000u / g_car.pace.gain_milli;
                if (target_cmd > BASE_SPEED_ALIGN * 2u) target_cmd = BASE_SPEED_ALIGN * 2u;
                if (target_cmd > BASE_SPEED_ALIGN) approach = (int16_t)target_cmd;
            }
            /* 进入停车区时从实发均值逐拍收油，最后20 mm仍用原定位速度。
             * 只在有可信反馈且还有足够距离时生效，故障和到位停车不经过斜坡。 */
            if (g_car.pace.valid_motion && g_car.pace.gain_milli &&
                pair + PAIR_COUNTS(20u) < PAIR_COUNTS(FINISH_RUN_MM) &&
                (g_control_ticks - frame_tick) * CONTROL_PERIOD_MS <= 50u) {
                int16_t fall = (int16_t)(12000u / g_car.pace.gain_milli);
                if (parking_speed > approach + fall) approach = parking_speed - fall;
            }
            /* 已经因回包延迟等原因降速，剩下的一小段不要再突然加速。 */
            if (parking_speed >= BASE_SPEED_ALIGN && approach > parking_speed) approach = parking_speed;
            parking_speed = approach;
            if (origin_pending || !dl || !dr) trim=0;  /* 任一条件成立时，清零或复位微调量。 */
            if (trim > parking_trim+3) trim=parking_trim+3;  /* 求出判断式，非零才执行分支，计算并保存微调量。 */
            if (trim < parking_trim-3) trim=parking_trim-3;  /* 求出判断式，非零才执行分支，计算并保存微调量。 */
            parking_trim=trim;  /* 设置停车差速补偿量，取值为微调量。 */
            send_wheel_command(approach+trim, approach-trim);  /* 更新轮速，稳定时仅定期重发。 */
            if (finish_tick == g_control_ticks) oled_show_status("END","RUN");  /* 停车段起始拍等于累计控制拍数时，提交两行状态文字。 */
            send_telemetry_if_due(0,-trim,approach,approach+trim,approach-trim,
                                  sampled_mask,route,0);  /* 按周期记录轨迹并发送遥测。 */
            return;  /* 结束本次调用，控制权交还调用者。 */
        }
        at8236_set_speed_all(0, 0);  /* 向四轮下发同侧相同的闭环目标。 */
        stop_retries = 3u;  /* 设置stop_retries，取值为3u。 */
        g_car.track.phase = END_STOPPED;  /* 设置停车阶段，取值为停车锁定。 */
        stop_sent_tick = g_control_ticks;  /* 设置stop_sent_tick，取值为累计控制拍数。 */
        g_car.track.state = reached ? RUN_FINISH : RUN_IDLE;  /* 设置运行阶段，取值为按条件选择两个候选值之一。 */
        if (reached) {  /* 到达目标距离标志非零时。 */
            g_car.track.finish_time_ms = pace_elapsed_ms(&g_car.pace, g_control_ticks);  /* 首条非零轮令到终点停车命令，包含避障等待。 */
            g_car.track.finish_dist_mm = odom_trip_mm(&g_car.odom);  /* 只在正常到位时锁存本趟中心行程。 */
        }
        send_telemetry_if_due(0,0,0,0,0,sampled_mask,route,1);  /* 按周期记录轨迹并发送遥测。 */
        signal_led_on();  /* 点亮低电平有效的指示灯。 */
        oled_show_status("STOP", reached ? "END" : obstacle_nearby ? "NEAR" :
            (origin_pending || g_control_ticks-frame_tick >= 150u/CONTROL_PERIOD_MS) ? "NO ENC" : "NO MOVE");  /* 提交两行状态文字。 */
        if (reached) oled_show_result(g_car.track.finish_time_ms, g_car.track.finish_dist_mm, g_car.pace.gain_milli);  /* 仅正常到达才显示成绩。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    /* 首个十字沿用最近的前进目标。中央可能一直和相邻路同时见黑，
     * 若只在中央单独见黑时更新，穿越速度可能一直等于起步第一拍。
     * 保存限速前的目标，交给同一个 pace_drive 限速，避免出十字时重复收速。 */
    if (route == START_X && !crossing && !leaving_loop && !missing && !corner &&
        !approach_ticks && !obstacle_nearby && !rejoining && g_car.avoid.state == AVOID_NORMAL &&
        previous_left > 0 && previous_right > 0)
        pass_speed = (previous_left + previous_right) / 2;  /* 相加再平分，去掉差速。 */
    /* 避障须在分叉计数、终点识别和丢线计时之前接管。绕行时仍采集两排
     * 探头、里程和遥测，但轮子在白地上的时间不计入正常循迹的丢线超时。 */
    if (!fault && g_car.track.state == RUN_LINEFOLLOW &&
        /* 回线后即使前方一直空旷，也要让避障状态机更新并解除交接限速。 */
        (g_car.avoid.state != AVOID_NORMAL || g_car.avoid.handoff_guard ||
         g_car.avoid.ahead || echo > 0)) {  /* 所列条件同时成立时。 */
        sensor_t raw_line = g_car.sensor;  /* 设置原始值黑线，取值为探头。 */

        uint8_t from_back = g_car.avoid.state == AVOID_BACK;
        uint8_t entering = g_car.avoid.state == AVOID_NORMAL;  /* 计算并保存entering。 */
        uint8_t eligible = !corner && !crossing && !wide && !exit_guard &&
            ((centered_ticks >= 4u && (physical_mask == 4u ||
             (front_center_age < 10u && (physical_mask == 0 || physical_mask == 6 || physical_mask == 12)))) ||
             ((physical_mask == 2u || physical_mask == 8u) && mid_valid &&
              abs_i16(mid_error) <= 50 && output_left > 0 && output_right > 0) ||
             /* 偏侧单线/三路连续线且障碍已经很近：不再等中排，直接允许绕障。 */
             (((physical_mask == 2u || physical_mask == 8u ||
                physical_mask == 7u || physical_mask == 0x1Cu)) && echo > 0 &&
              echo <= (int16_t)AVOID_SIDE_LINE_NEAR_CM &&
              output_left > 0 && output_right > 0) ||
             /* 宽一点的线常常稳定压住中间两路（6/12），不一定经过 0x04；
              * 中排有没有数据都允许启动直线绕障，避免中排未接时完全不能绕。 */
             ((physical_mask == 6u || physical_mask == 12u) &&
              output_left > 0 && output_right > 0));  /* 计算并保存eligible。 */
        if (from_back && !g_car.avoid.confirm_from_gap) {
            /* 斜着切回原道时，左二可能只亮一拍。用本拍的先后次序，不等多数滤波。 */
            uint8_t f = front_sample_now;
            if (f == 4u || f == 6u || f == 12u || f == 14u ||
                (g_car.avoid.back_center_seen && (f & 3u) && !(f & 24u)) ||
                (g_car.avoid.verifying && f == 8u))
                physical_mask = f;
        }
        sensor_select(&raw_line, physical_mask);  /* 从当前位图计算线位、偏差和丢线标志。 */
        /* 正前方新近障回波可直接进入双回波确认，不依赖前中排线型。
         * 远距离无线段接近仍使用上面的路线判据。 */
        if (echo > 0 && echo <= (int16_t)OBSTACLE_STOP_CM) eligible = 1;  /* 所列条件同时成立时，将eligible置为1。 */
        g_car.avoid.drive_gain = g_car.pace.gain_milli; /* 回转时保留巡航标定值。 */
        if (avoid_step(&g_car.avoid, g_control_ticks, echo, eligible, &raw_line,
                       &output_left, &output_right)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
            /* LINE OK 仅表示已经出环，不能让旧文字覆盖避障的当前阶段。 */
            if (shown_avoid != g_car.avoid.state && g_car.avoid.state != AVOID_FAILED) {
                static const char * const phases[] = {
                    "TRACK", "S1 CHECK", "S2 LEFT", "S3 OUT", "S4 ALIGN",
                    "S5 PASS", "S6 RIGHT", "S7 BACK", "S8 ALIGN", "S9 SEEK"
                };
                shown_avoid = g_car.avoid.state;
                oled_show_ring(shown_avoid <= AVOID_SEEK ? phases[shown_avoid] : "GAP");
            }
            join_ticks = 0;
            g_car.sensor = raw_line;  /* 设置探头，取值为原始值黑线。 */
            previous_stop = 1;  /* 将上次停车置为1。 */
            gap_memory_valid = 0;  /* 清零或复位gap_memory_valid。 */
            front_at_middle(&raw_line, PATH_RESET);  /* 按轮程查找中排此时经过的历史线位。 */
            arc_steer = curve_memory = last_steer = 0;  /* 计算并保存平滑后的弧线转向量。 */
            missing = found_count = corner_count = centered_ticks = speed_ticks = 0;  /* 计算并保存丢线标志。 */
            x_enabled = 0;  /* 清零或复位交点采样模式。 */
            left_wide_history = right_wide_history = junction_votes = entry_votes = 0;  /* 计算并保存左宽线历史记录。 */
            exit_fork_votes = fork_clear_ticks = 0;  /* 计算并保存出口分叉确认票数。 */
            front_center_age = 255u;  /* 设置前排中央位置经过时间，取值为255u。 */
            direction = 0;  /* 清零或复位最近纠偏方向。 */
            pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
            /* 改速及停车立即发送。同一轮令每100ms保活，留出板端处理查询的时间。 */
            /* 原控制器始终读自己的逻辑轮令，串口则按本拍真正下发的值判断是否要更新。 */
            previous_left = g_car.pace.left;
            previous_right = g_car.pace.right;
            pace_mode = PACE_AVOID;
            if (g_car.avoid.state == AVOID_CONFIRM && g_car.pace.gain_milli &&
                output_left > 0 && output_right > 0) {
                /* 驱动板的110是轮令，快车上可能已经超过接近时的实际车速。
                 * 等待第二次测距期间只收油。紧急制动给出的零速不会进入本分支。 */
                uint32_t age = (g_control_ticks - g_car.avoid.entered) * CONTROL_PERIOD_MS;
                int16_t cap = (int16_t)(PACE_CONFIRM_MM_S * 1000u / g_car.pace.gain_milli);
                int16_t previous = (previous_left + previous_right) / 2;
                if (cap > AVOID_CONFIRM_SPEED) cap = AVOID_CONFIRM_SPEED;
                cap = age < 80u ? (int16_t)(cap * (80u - age) / 80u) : 0;
                if (cap > previous) cap = previous > 0 ? previous : 0;
                output_left = output_right = cap;
            }
            if (g_car.avoid.state == AVOID_CONFIRM || g_car.avoid.return_near || g_car.avoid.limit_check)
                pace_mode = PACE_STANDARD;  /* 优先执行已有安全轮令。 */
            else if (g_car.avoid.state == AVOID_GAP_APPROACH) {
                if (approach_object && g_car.pace.gain_milli)
                    g_car.pace.road_limit = approach_speed_limit(approach_cm);
            }
            pace_drive(&g_car.pace, g_control_ticks, pace_mode, output_left, output_right);
            /* S9 找线成功后还会在避障分支发最后一拍。下一拍同样从补偿后轮令接续。 */
            if (g_car.avoid.state == AVOID_NORMAL && g_car.avoid.handoff_guard) {
                output_left = g_car.pace.left;
                output_right = g_car.pace.right;
            }
            if (entering || previous_left != g_car.pace.left || previous_right != g_car.pace.right ||
                g_control_ticks - avoid_command_tick >=
                    ((avoid_can_wait_encoder(g_car.avoid.state) && !output_left && !output_right &&
                      g_control_ticks - g_car.avoid.encoder_tick > AVOID_ENCODER_TIMEOUT_MS / CONTROL_PERIOD_MS)
                     ? 250u : 100u) / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                at8236_set_speed_all(g_car.pace.left, g_car.pace.right);  /* 避障仍保留独立的发送节奏。 */
                avoid_command_tick = g_control_ticks;  /* 设置避障指令时刻，取值为累计控制拍数。 */
            }
            send_telemetry_if_due(raw_line.error, (g_car.pace.right-g_car.pace.left)/2,
                (g_car.pace.left+g_car.pace.right)/2, g_car.pace.left, g_car.pace.right, physical_mask,
                route, g_car.avoid.state == AVOID_FAILED);  /* 按周期记录轨迹并发送遥测。 */
            if (g_car.avoid.state == AVOID_FAILED) {  /* 运行阶段等于故障停车时。 */
                static uint32_t fault_page_tick;  /* 跨调用保留故障页号时刻。 */
                static uint8_t fault_page;  /* 跨调用保留故障页号。 */
                if (!shown_fault) {  /* 已显示的故障为零时。 */
                    fault_page_tick = g_control_ticks;  /* 设置故障页号时刻，取值为累计控制拍数。 */
                    fault_page = 0;  /* 清零或复位故障页号。 */
                    oled_show_avoid_fault(g_car.avoid.failure, g_car.avoid.failed_stage,
                        at8236_requests() - g_car.avoid.stage_requests,
                        at8236_encoder_frame() - g_car.avoid.stage_frames,
                        at8236_rx_bytes() - g_car.avoid.stage_bytes,
                        at8236_rx_errors() - g_car.avoid.stage_errors,
                        previous_left, previous_right);  /* 更新显示 oled_show_avoid_fault。 */
                }
                if (g_car.avoid.failure && g_car.avoid.failure[0] == 'E' &&
                    g_control_ticks - fault_page_tick >= 2000u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                    fault_page_tick = g_control_ticks;  /* 设置故障页号时刻，取值为累计控制拍数。 */
                    fault_page ^= 1u;  /* 故障页号翻转掩码指定的位。 */
                    if (fault_page) oled_show_encoder_jump(g_car.avoid.start_l, g_car.avoid.jump_l,
                        g_car.avoid.start_r, g_car.avoid.jump_r);  /* 故障页号非零时，更新显示 oled_show_encoder_jump。 */
                    else oled_show_status("V3 ENC JUMP", "0=START 1=FAULT");  /* 前面分支未命中，提交两行状态文字。 */
                }
                shown_fault = 4;  /* 设置已显示的故障，取值为4。 */
            } else update_oled_if_due(raw_line.error, g_car.pace.left, g_car.pace.right);  /* 屏幕显示换算后的实际指令。 */
            return;  /* 结束本次调用，控制权交还调用者。 */
        }
        if (!entering) {
            /* 接近障碍的确认被撤销时同样接续实发轮令，不能沿用 avoid_step 清零的临时值。 */
            /* 避障基础轮令还没乘低速补偿。交接时同时对齐斜坡和上一拍参照，
             * 否则撤掉助力的一拍，两侧会一起降速，再从较低的速度重新爬升。 */
            output_left = previous_left = g_car.pace.left;
            output_right = previous_right = g_car.pace.right;
            /* S7/S9 已经确认回线，本拍交给普通循迹。只让断线接近保留过渡。 */
            rejoining = g_car.avoid.handoff_guard == AVOID_GAP_GUARD;
            /* 起绕前可能还锁着上一个弯，回线后不能沿用旧弯的方向和计时。 */
            if (!rejoining && g_car.avoid.completed && g_car.avoid.handoff_guard) {
                /* 中央与左侧同时压线时，交接当拍由左侧决定转向，避免中央稀释偏差。 */
                if (from_back && (physical_mask & 3u) && !(physical_mask & 24u))
                    physical_mask &= 3u;
                corner = corner_candidate = branch_lock = exit_guard = 0;
                g_car.pace.trim_ticks = g_car.pace.edge_ticks = 0;
                /* S7 直接交给前排循迹，跳过按旧航向回正的过渡。
                 * 若道路限速比内侧纠偏的目标还低，直接交给原有的限速器。
                 * 两套斜坡叠加会压低差速，车头在探头间的白缝中停留过久。 */
                if (!from_back && previous_left > 0 && previous_right > 0 && (raw_line.raw & 4u) &&
                    ramp_room) {
                    join_ticks = 1500u / CONTROL_PERIOD_MS;
                    join_start = g_car.odom.distance_mm;
                    /* 车头居中时仍有航向误差。半差速/车速约为 -轮距×航向角/(2×前探距)。
                     * 只在双轮方向可信时使用，且把修正量限制在车速的 18% 以内。 */
                    join_trim = g_car.avoid.signed_feedback == 3u &&
                        g_car.avoid.heading_rad >= -0.4f && g_car.avoid.heading_rad <= 0.4f &&
                        (previous_right - previous_left) * g_car.avoid.heading_rad < 0.0f ?
                        (int16_t)(-625.0f * g_car.avoid.heading_rad) : 0;
                    if (join_trim > 180) join_trim = 180;
                    if (join_trim < -180) join_trim = -180;
                }
            }
        }
    }
    if (shown_avoid && g_car.avoid.state == AVOID_NORMAL) {
        shown_avoid = 0;
        oled_show_ring("TRACK");
    }
    /* 出环时只选中间三路，原始五路仍用于终点和遥测。 */
    if (route == UPPER_IN && (crossing || leaving_loop))
        physical_mask = tangent_line(physical_mask, exit_branch);
    /* 普通循迹刚接管时仍可能跨在原入口。只在这一排间距内选取
     * 靠直线的一簇；保留真实单侧窄线，下一处普通弯仍能及时纠偏。 */
    if (filter_old_entry) {  /* filter_old_entry非零时。 */
        if (route != UPPER_IN || g_car.odom.distance_mm - handoff_mm >= SENSOR_ROW_GAP_MM ||
            (g_control_ticks - handoff_tick) * CONTROL_PERIOD_MS >= 3000u)  /* 任一条件成立时。 */
            filter_old_entry = 0;  /* 清零或复位filter_old_entry。 */
        else if (physical_mask == 5u || physical_mask == 20u || physical_mask == 21u)  /* 前面分支未命中，任一条件成立时。 */
            physical_mask = 4u;  /* 设置前排滤波后的黑线位图，取值为4u。 */
        else if (physical_mask == 18u || physical_mask == 22u)  /* 前面分支未命中，任一条件成立时。 */
            physical_mask &= 6u;  /* 前排滤波后的黑线位图按掩码保留指定位。 */
    }

    /* 转入环岛的一瞬，前排绕车身中心扫过原直线。车头偏移超过外探头跨度
     * 后才离开重叠区。以两轮行程差估算转角，内轮里程再提供独立的释放条件。 */
    if (route == LOWER_OUT && !loop_exit_armed && g_car.pace.valid_motion &&
        lower_entry_mm - first_fork_mm >= SENSOR_ROW_GAP_MM / 2u &&
        g_car.odom.distance_mm - lower_entry_mm < SENSOR_ROW_GAP_MM / 2u &&
        g_control_ticks - lower_entry_tick < TURN_TIMEOUT_TICKS / 4u) {
        uint32_t l = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FL), lower_entry_inner);
        uint32_t r = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), lower_entry_outer);
        uint32_t arc = (AVOID_TRACK_MM * 3u / 10u) * ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q;
        leaving_entry = r <= l || r - l < arc;
        if (leaving_entry) physical_mask &= 7u;
    }
    /* 在后方直线附近，右侧孤立见线可能只是横线扫过。只在有进度证据、
     * 且没有避障和已锁定的急转时，提前保护短暂的外探头跳变。
     * 保留原始 sampled_mask 给分叉识别与记录，选线时仍可使用真正的中央线。 */
    if (route == LOWER_OUT && !rejoining && !obstacle_nearby &&
        ((loop_exit_armed && fork_phase != WAIT_FRONT_FORK &&
          !(physical_mask & 7u) && (physical_mask || rear_right_ticks)) ||
         (g_car.pace.valid_motion && !corner &&
          g_car.odom.distance_mm - lower_entry_mm >= 2u * LOWER_RING_RADIUS_MM &&
          (physical_mask & 16u) && (!loop_exit_armed || !(physical_mask & 7u))))) {
        uint8_t window = (!loop_exit_armed ? 600u :
                          fork_phase == CLEAR_REAR_FORK ? 240u : 100u) / CONTROL_PERIOD_MS;
        if (rear_right_ticks < 255u) rear_right_ticks++;
        if (rear_right_ticks <= window) {
            rear_arc_hold = 1;
            physical_mask &= 4u;
            direction = -1;  /* 短白期间继续向左跟弧。 */
        }
    } else rear_right_ticks = 0;
    mask = physical_mask;  /* 设置选出的支路线形，取值为前排滤波后的黑线位图。 */
    if (mask == 0x04u) front_center_age = 0;  /* 选出的支路线形等于0x04u时，清零或复位前排中央位置经过时间。 */
    else if (front_center_age < 255u) front_center_age++;  /* 前面分支未命中，前排中央位置经过时间小于255u时，前排中央位置经过时间加一。 */
    /* 每一簇连续黑点仅保留最低位。单线从中央扫到左右时仍是一簇。 */
    /* 位运算示例：若五位 mask 为 00111，mask 左移一位变成 01110。
     * 与移位值的反码相与得到 00001，即这一片连续黑点的起始位。
     * 出现两个起始位说明图上有两簇黑点。 */
    groups = mask & ~(mask << 1);  /* 左移到对应位再参与计算，写入各簇黑线的起始位。 */
    single_line = groups && !(groups & (groups - 1u)) &&
                  !(mask & (mask << 1) & (mask << 2));  /* 左移到对应位再参与计算，写入单簇窄线标志。 */
    split_left = left_fork_shape(mask, front_center_age);  /* 只有多数滤波后的读数可以投票。 */
    /* 原始读数通常比多数滤波早一拍。第一处分叉预收油，跨过后方干扰线
     * 才预收出岛差速。单拍信号只影响轮速，不能提前选择出口。 */
    if (((route == LOWER_FIRST && crossing_armed && !exit_guard && !crossing) ||
         (route == LOWER_OUT && loop_exit_armed && fork_phase == WAIT_FRONT_FORK)) &&
        left_fork_shape(front_sample_now, front_center_age))
        fork_preview = split_left ? 2u : 1u;
    /* 入环先直过第一处分叉，再沿第二处分叉左转。运动反馈有效时要求
     * 至少走一个前后排距，防止同一条宽胶带被数成两个入口。 */
    if (route == LOWER_FIRST && crossing_armed && !exit_guard && !crossing) {  /* 所列条件同时成立时。 */
        uint8_t bridged = 0;
        /* 两条线有时恰好落在相邻的采样时刻。外探头已有两拍证据，且没有
         * 经过左二单线就跳到中央，才作为第一处分叉。仍须看到独立的第二处分叉。 */
        if (g_car.pace.valid_motion && (physical_mask & 1u) && !(physical_mask & 28u)) {
            if (entry_edge < 2u) entry_edge++;
            else entry_edge = 2u;
        } else if (g_car.pace.valid_motion && !physical_mask && entry_edge >= 2u && entry_edge < 4u) {
            /* 细线落到探头间隙时，最多跨过两拍全白。长时间空白不算分叉。 */
            entry_edge++;
        } else {
            bridged = g_car.pace.valid_motion && entry_edge >= 2u && (physical_mask & 4u) && !(physical_mask & 24u);
            entry_edge = 0;
        }
        tangent_history = (uint8_t)(((tangent_history << 1) | !!split_left) & 15u);
        if (split_left || bridged) {
            if (bridged || ((tangent_history & 3u) == 3u && (groups & (groups - 1u))) ||
                tangent_history == 7u || tangent_history == 11u ||
                tangent_history == 13u || tangent_history == 15u) {
                route = LOWER_CLEAR;
                first_fork_mm = g_car.odom.distance_mm;
                fork_motion_hold = g_car.pace.valid_motion ? PACE_STALE_MS / CONTROL_PERIOD_MS : 0u;
                tangent_ticks = 0;  /* 清零或复位tangent_ticks。 */
            }
            /* 继续跟右边的底线，保留车身偏离时的纠偏信息。 */
            mask &= 0x1cu;  /* 选出的支路线形按掩码保留指定位。 */
        } else tangent_ticks = 0;  /* 前面分支未命中，清零或复位tangent_ticks。 */
    } else if (route == LOWER_CLEAR) {  /* 前面分支未命中，当前赛道路段等于两分叉之间时。 */
        /* 短暂丢帧时保留两分叉的里程间隔。一直没有可信反馈才允许靠线形区分。 */
        if (g_car.pace.valid_motion) fork_motion_hold = PACE_STALE_MS / CONTROL_PERIOD_MS;
        else if (fork_motion_hold) fork_motion_hold--;
        if (single_line && (mask & 14u) &&
            (!fork_motion_hold || g_car.odom.distance_mm - first_fork_mm >= SENSOR_ROW_GAP_MM)) {
            if (++tangent_ticks >= 3u) {  /* 检查经过的节拍是否满足时间限制。 */
                route = LOWER_IN;  /* 设置当前赛道路段，取值为下环入口。 */
                tangent_ticks = 0;  /* 清零或复位tangent_ticks。 */
            }
        } else tangent_ticks = 0;  /* 前面分支未命中，清零或复位tangent_ticks。 */
        if (split_left) mask &= 0x1cu;  /* split_left非零时，选出的支路线形按掩码保留指定位。 */
    }
    /* 入口选左支。进入下圆后保留全部五位，直到确认 RING OUT。 */
    if (split_left && route == LOWER_IN && crossing_armed && !crossing && !exit_guard) {  /* 所列条件同时成立时。 */
        mask &= 3u;  /* 选出的支路线形按掩码保留指定位。 */
    }
    if (route != LOWER_OUT) near_lower_tangent = 0;  /* 当前赛道路段不等于下环内部时，清零或复位near_lower_tangent。 */
    else if (loop_exit_armed) {  /* 前面分支未命中，loop_exit_armed非零时。 */
        uint32_t outer = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), lower_entry_outer);  /* 计算跨计数器回绕的脉冲差，写入外侧。 */
        uint32_t inner = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FL), lower_entry_inner);  /* 计算跨计数器回绕的脉冲差，写入内侧。 */
        uint32_t outer_full = LOWER_TANGENT_COUNTS(LOWER_RING_RADIUS_MM + AVOID_TRACK_MM / 2u);  /* 计算并保存outer_full。 */
        uint32_t inner_full = LOWER_TANGENT_COUNTS(LOWER_RING_RADIUS_MM - AVOID_TRACK_MM / 2u);  /* 计算并保存inner_full。 */
        uint32_t turn = outer > inner ? outer - inner : 0;  /* 设置避障半差速，取值为按条件选择两个候选值之一。 */
        /* 接近整圈后释放环内最小轮差；该轮程标记不批准出岛。
         * 两轮各自都已走够时，可补偿轮程差低估转角。 */
        if ((inner && outer && turn >= LOWER_TANGENT_COUNTS(AVOID_TRACK_MM)) ||
            ((!inner || inner >= inner_full) && outer >= outer_full) ||
            (!outer && inner >= inner_full))  /* 所列条件同时成立时。 */
            near_lower_tangent = 1;  /* 将near_lower_tangent置为1。 */
    }
    /* 横扫后方直线时，宽黑、分簇、右侧和短暂中央单线可交替出现。
     * 每次再次见到歧义线型，重新等待120ms；只对白地不续期。 */
    if (route != LOWER_OUT || !loop_exit_armed) ring_noise_hold = 0;  /* 任一条件成立时，清零或复位ring_noise_hold。 */
    else if (physical_mask && (!single_line || (physical_mask & 16u)))  /* 前面分支未命中，所列条件同时成立时。 */
        ring_noise_hold = 120u / CONTROL_PERIOD_MS;  /* 计算并保存ring_noise_hold。 */
    else if (ring_noise_hold) ring_noise_hold--;  /* 前面分支未命中，ring_noise_hold非零时，ring_noise_hold减一。 */
    sensor_select(&g_car.sensor, mask);  /* 从当前位图计算线位、偏差和丢线标志。 */
    /* Ω切点两条黑线可能相贴。中心和恰好一侧外沿同时有效即可候选，
     * 左右方向由下面的连续采样确认，不要求中间出现白色间隔。 */
    fork = (mask & 0x04u) && ((mask & 0x11u) == 0x01u ||
                               (mask & 0x11u) == 0x10u);  /* 计算并保存分叉线形。 */
    /* 斜穿横线可能依次看到左三路、右三路，两端从未同时压线。
     * 留存最近8次前排原始滤波结果；两侧各至少出现两次才算横扫。
     * 普通弯持续只有一侧压线，不会仅凭时间升级成十字。 */
    left_wide_history = (uint8_t)((left_wide_history << 1) | ((physical_mask & 23u) == 7u));  /* 左移到对应位再参与计算，写入左宽线历史记录。 */
    right_wide_history = (uint8_t)((right_wide_history << 1) | ((physical_mask & 29u) == 28u));  /* 左移到对应位再参与计算，写入右宽线历史记录。 */
    cross_pattern = ((physical_mask & 0x15u) == 0x15u || physical_mask == 27u) ||
                    ((left_wide_history & (left_wide_history - 1u)) &&
                     (right_wide_history & (right_wide_history - 1u)) &&
                     physical_mask);  /* 计算并保存横向交叉证据。 */
    if (previous_stop || fault || missing || (g_car.sensor.lost && !corner) ||
        g_car.avoid.state != AVOID_NORMAL || (output_left < 0 && output_right < 0)) motion = PATH_RESET;  /* 所列条件同时成立时，设置运动，取值为PATH_RESET。 */
    else if (output_left <= 0 || output_right <= 0 || (corner && !branch_lock)) motion = PATH_TURN;  /* 前面分支未命中，所列条件同时成立时，设置运动，取值为PATH_TURN。 */
    else motion = PATH_FORWARD;  /* 前面分支未命中，设置运动，取值为PATH_FORWARD。 */
    past = front_at_middle(&g_car.sensor, motion);  /* 按轮程查找中排此时经过的历史线位，写入past。 */
    if (past) {  /* past非零时。 */
        g_car.path_matches++;  /* g_car.path_matches加一。 */
        if (past->before_turn) g_car.path_resumed++;  /* past->before_turn非零时，g_car.path_resumed加一。 */
    }
    middle_position = estimate_middle(&g_car.sensor, past, &middle_usable);  /* 结合两排读数估算底盘位置，写入估算的底盘横向偏差。 */
    /* 前排居中时逐拍提速，偏离时逐拍回落，
     * 避免一次漏检就把直行速度切到最低。外侧压线则由本拍误差直接限速。 */
    /* 中央一路连续压线即可累计居中；中排偏一点不再清零，
     * 否则实车中排未接/略偏时永远达不到绕障条件。 */
    if (g_car.sensor.raw == 0x04u) {  /* 探头位图等于0x04u时。 */
        if (centered_ticks < ARC_CENTER_TICKS) centered_ticks++;  /* 居中确认拍数小于ARC_CENTER_TICKS时，居中确认拍数加一。 */
    } else if (centered_ticks) centered_ticks--;  /* 前面分支未命中，居中确认拍数非零时，居中确认拍数减一。 */
    /* 速度和居中证据分别计数，内探头只改变转向误差。 */
    inner_speed = physical_mask == 2u || physical_mask == 8u;  /* 计算并保存内侧速度。 */
    if (inner_speed || physical_mask == 4u || physical_mask == 6u || physical_mask == 12u) {  /* 任一条件成立时。 */
        if (speed_ticks < ARC_CENTER_TICKS) speed_ticks++;  /* 加速进度小于ARC_CENTER_TICKS时，加速进度加一。 */
    } else if (speed_ticks) speed_ticks--;  /* 前面分支未命中，加速进度非零时，加速进度减一。 */
    state = track_step(&g_car.track, g_car.odom.time_ms, servo_scan_active());  /* 检查起步延时和扫描状态，更新运行阶段，写入运行阶段。 */
    /* 上圈出口、最后十字和终点用同一组横扫证据。一次只记一个地标：
     * 已走离上一地标的窄线后，从外侧探头起累计短窗口内真正扫过的位。 */
    if (state == RUN_LINEFOLLOW && !fault && route >= UPPER_OUT && !loop_tail) {  /* 所列条件同时成立时。 */
        uint8_t bits = front_sample_now;  /* 设置本拍黑线位，取值为本拍未经滤波的五路读数。 */
        uint8_t white_bits = (uint8_t)(31u ^ bits);  /* 计算并保存白色探头位。 */
        /* Do not count the tail of the upper X as the final crossing.
         * Require a narrow approach and separation on every detection path. */
        return_ready = route == RETURN_X && !crossing && !rejoining &&
            departed_ticks >= 8u &&
            (g_car.odom.distance_mm - junction_origin_mm >= 100u ||
             (g_control_ticks-crossing_start)*CONTROL_PERIOD_MS >= 900u);  /* 计算并保存允许识别最后十字。 */
        /* 下方十字可能先出现 00111、01110、11100 或分开的黑点。
         * 等四路全黑才保速已经太迟。仅返程离开上交点后，允许沿
         * 最近一次直行速度短暂跨过横线前缘，不提前判定终点区。
         * 只要全白、近障或出现明确的单侧窄线，就交回原控制器。 */
        if (route == RETURN_X && !crossing && !leaving_loop && !rejoining &&
            !obstacle_nearby && departed_ticks >= 8u && !corner &&
            previous_left > 0 && previous_right > 0) {  /* 所列条件同时成立时。 */
            uint8_t wide_edge = (bits & 4u) && ((bits & 17u) || bits == 14u);  /* 计算并保存wide_edge。 */
            if (wide_edge &&
                g_car.odom.distance_mm - junction_origin_mm >= 100u) {  /* 所列条件同时成立时。 */
                if (approach_ticks < 250u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
                    approach_ticks++;  /* 接近拍数加一。 */
                    hold_return = 1;  /* 将返程过横线时保持航向置为1。 */
                }
            } else approach_ticks = 0;  /* 前面分支未命中，清零或复位接近拍数。 */
        } else approach_ticks = 0;  /* 前面分支未命中，清零或复位接近拍数。 */
        /* 出了上圈，下一处宽横线就是最后十字。即使五路中恰有一路
         * 漏黑，也在本拍锁住直行；不能再用剩下的黑点计算偏转。 */
        if (return_ready && !leaving_loop &&
            (center_to_black || !(white_bits & (white_bits - 1u)))) {  /* 所列条件同时成立时。 */
            route = FINISH_BLOCK;  /* 设置当前赛道路段，取值为终点路段。 */
            departed_ticks = sweep_bits = 0;  /* 计算并保存离开上个路口的窄线拍数。 */
            corner = missing = 0;  /* 计算并保存急弯锁定方向。 */
        }
        if (bits && !(bits & 17u) && bits != 14u && departed_ticks < 8u)  /* 所列条件同时成立时。 */
            departed_ticks++;  /* 离开上个路口的窄线拍数加一。 */
        else if (departed_ticks < 8u) departed_ticks = 0;  /* 前面分支未命中，离开上个路口的窄线拍数小于8u时，清零或复位离开上个路口的窄线拍数。 */
        if (return_ready && !leaving_loop) {  /* 所列条件同时成立时。 */
            if (g_control_ticks - sweep_start > 250u / CONTROL_PERIOD_MS) sweep_bits = 0;  /* 检查经过的节拍是否满足时间限制，清零或复位短时扫过的探头集合。 */
            if (!sweep_bits && (bits & 17u)) sweep_start = g_control_ticks;  /* 所列条件同时成立时，设置扫掠起点，取值为累计控制拍数。 */
            if (sweep_bits || (bits & 17u)) sweep_bits |= bits;  /* 任一条件成立时，短时扫过的探头集合置位，保留其他位。 */
            transverse = sweep_bits == 31u;  /* 计算并保存横线确认标志。 */
        }
        if (route == FINISH_BLOCK && !end_ready) {  /* 所列条件同时成立时。 */
            /* 漏掉第三块时仍保留全白保护，报告丢线而非到达终点。 */
            if (bits) missing = 0;  /* 本拍黑线位非零时，清零或复位丢线标志。 */
            else if (!missing) { missing = 1; missing_since = g_control_ticks; }  /* 前面分支未命中，丢线标志为零时，将丢线标志置为1，设置开始丢线的节拍，取值为累计控制拍数。 */
            else if (g_control_ticks - missing_since >= 1000u / CONTROL_PERIOD_MS) {  /* 前面分支未命中，检查经过的节拍是否满足时间限制。 */
                fault = stop = 1;  /* 计算并保存锁存故障号。 */
                output_left = output_right = 0;  /* 计算并保存左轮输出指令。 */
                goto publish_wheels;  /* 跳到publish_wheels统一执行后续处理。 */
            }
            goto publish_wheels; /* 终点直道统一在下发前决定轮速。 */
        }
    }
    if (fault || state == RUN_IDLE || state == RUN_FINISH) {  /* 任一条件成立时。 */
        stop = 1;  /* 将停轮请求置为1。 */
        was_running = 0;  /* 清零或复位was_running。 */
    } else {  /* 前面分支未命中。 */
        if (!was_running) {  /* was_running为零时。 */
            pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
            was_running = 1;  /* 将was_running置为1。 */
        }
        /* 一次全黑只触发一次直行；持续黑区不能不断重启计时。
         * 直行期间仍逐周期采样，结束当拍就按最新读数重新判线。 */
        /* 确认已经离开入口，才按两轮转角开放出口检测。圆弧上前后排不会同时
         * 居中，用中排居中作为硬条件会使车辆一直停留在 RING IN。 */
        if (loop_entered && !loop_exit_armed) {  /* 所列条件同时成立时。 */
            /* 离开切点和最短入圆时间分别确认。一旦沿真实单线前行过，
             * 后面一次宽线/急弯不应抹掉这个事实。 */
            uint32_t outer = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), lower_entry_outer);  /* 计算跨计数器回绕的脉冲差，写入外侧。 */
            uint32_t inner = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FL), lower_entry_inner);  /* 计算跨计数器回绕的脉冲差，写入内侧。 */
            if (loop_clear < 30u) {  /* 环形段离开确认小于30u时。 */
                if ((!corner || !branch_lock) && single_line && output_left + output_right > 0 &&
                        (physical_mask & 14u)) loop_clear++;
                else if (loop_clear) loop_clear--; /* 短暂扫到边缘时逐拍扣减单线证据。 */
            }
            if (loop_clear >= 30u && g_control_ticks - lower_entry_tick >= LOWER_EXIT_DELAY_TICKS &&
                (at8236_encoder_frame() == lower_entry_frame ||
                 (inner && outer > inner && outer-inner >= LOWER_EXIT_ARC_COUNTS) ||
                 encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), lower_entry_outer) >=
                    (LOWER_RING_RADIUS_MM + AVOID_TRACK_MM/2u) * 5u *
                    ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q ||
                 g_car.odom.distance_mm - lower_entry_mm >=
                    (LOWER_RING_RADIUS_MM - AVOID_TRACK_MM / 2u) * 5u)) {  /* 所列条件同时成立时。 */
                loop_exit_armed = 1;  /* 将loop_exit_armed置为1。 */
                ring_event = "RING ARM  ";  /* 计算并保存OLED路线提示。 */
            }
        }
        /* 已确认单侧支线后，换向斜坡期间扫过横线不能马上撤销转向。
         * 最长保护窗口结束后，横跨两端的路口仍可按正常规则接管。 */
        committing = corner && branch_lock &&
            (g_control_ticks - corner_since) * CONTROL_PERIOD_MS < BRANCH_GUARD_MS;  /* 计算并保存committing。 */
        /* 先跨过后方直线，再分离出一段单线，最后才接受前方直线。
         * 右端信号参与记录，但只有在进度与线形相互印证时才能触发出岛。 */
        if (route == LOWER_OUT && loop_exit_armed && !rejoining) {
            uint8_t moving = g_car.pace.valid_motion;
            uint8_t separated = (groups & (groups - 1u)) != 0;
            uint8_t right_split = moving && separated && (physical_mask & 24u);
            uint8_t right_edge = moving && (sampled_mask & 16u);
            uint8_t right_pair = sampled_mask & 24u; /* 单独取右二、右一两位。 */
            uint32_t distance = g_car.odom.distance_mm - rear_fork_mm;
            /* 若早先遇到的是干扰，真正的后方直线可能现在才扫到右一。
             * 右侧单独来线要同时有转角和扫线证据，左右都有线时可二选一。
             * 仅左二曾压线不能证明经过了后方交点，遇到干扰后它也会短暂见黑。 */
            uint8_t confirmed = (sampled_mask & 3u) ?
                (near_lower_tangent || rear_swept) :
                (rear_swept && (near_lower_tangent ||
                    (right_pair == 24u && distance >= SENSOR_ROW_GAP_MM)));
            uint8_t rear_edge = right_edge && (fork_phase == WAIT_REAR_FORK || !confirmed);
            uint8_t split = split_left || right_split || rear_edge;

            if (fork_phase == CLEAR_REAR_FORK) {
                /* 右一重新出现时，把距离起点放在它的上升沿。若每拍都重置，
                 * 再宽的线看起来也只有零毫米。已确认扫线则不再重置。 */
                if (sampled_mask & 16u) {
                    if (!rear_swept && !(rear_shape & 16u)) {
                        rear_fork_mm = g_car.odom.distance_mm;
                        distance = 0;
                    }
                    fork_clear_ticks = 0;
                }
                /* 右一持续命中且右二变化，或右侧两点一起走过两个探头间距，
                 * 都能支持后方交点确实存在。若右一直接跳到右二，另外三位必须
                 * 保持不变。中线或左侧仍见黑时，两条线可能重叠，只记弱证据。 */
                if (((rear_shape & right_pair & 16u) && (rear_shape & 24u) != right_pair) ||
                    (right_pair == 24u && distance >= 2u * FRONT_PITCH_MM))
                    rear_swept = SWEEP_CLEAN;
                else if (!rear_swept && (rear_shape & 16u) && right_pair == 8u &&
                     ((rear_shape ^ sampled_mask) & 7u) == 0u &&
                     distance >= FRONT_PITCH_MM)
                    rear_swept = (rear_shape & 7u) ? SWEEP_MIXED : SWEEP_CLEAN;
                /* 右一持续一个探头间距之后才允许跨越空白。否则一闪而过的
                 * 右一会与稍后重新出现的右二拼成一次并不存在的扫线。 */
                if ((sampled_mask && (sampled_mask != (rear_shape & 7u) || fork_clear_ticks >= 2u)) ||
                    distance < FRONT_PITCH_MM ||
                    distance >= SENSOR_ROW_GAP_MM / 2u) rear_shape = sampled_mask;
                if ((single_line && (physical_mask & 14u) && !(physical_mask & 17u)) ||
                    (rear_swept && sampled_mask == 8u)) {
                    if (physical_mask == 2u) rear_arc_seen = 1;
                    if (fork_clear_ticks < ARC_CENTER_TICKS) fork_clear_ticks++;
                    if (fork_clear_ticks >= ARC_CENTER_TICKS &&
                        (distance >= SENSOR_ROW_GAP_MM / 2u || (!moving && rear_arc_seen)))
                        fork_phase = WAIT_FRONT_FORK;
                } else if (!physical_mask && fork_clear_ticks) {
                    fork_clear_ticks--;  /* 探头间的窄白缝不抹掉全部记录。 */
                } else {
                    fork_clear_ticks = 0;
                    rear_arc_seen = 0;
                }
            } else {
                /* 在有里程的情况下，还可能是两条胶带已经粘成一簇。要有额外
                 * 一排探头的前进量，才允许由正在向右展开的线代替分离的两簇。 */
                uint8_t continuing = fork_phase == WAIT_FRONT_FORK && moving &&
                    rear_swept && (near_lower_tangent || rear_swept == SWEEP_CLEAN) &&
                    (physical_mask & 24u) &&
                    distance >= SENSOR_ROW_GAP_MM;
                uint8_t visible = (physical_mask & 3u) || right_split || rear_edge || continuing;
                if (ring_fork_seen(&exit_fork_votes, split || continuing, visible)) {
                    exit_fork_votes = 0;
                    if (fork_phase == WAIT_REAR_FORK || rear_edge) {
                        fork_phase = CLEAR_REAR_FORK;
                        fork_clear_ticks = rear_arc_seen = 0;
                        rear_fork_mm = g_car.odom.distance_mm;
                        rear_shape = sampled_mask;
                        rear_swept = SWEEP_NONE;
                    } else {
                        exit_fork_seen = 1;
                        exit_branch = moving;
                    }
                }
            }
        } else {  /* 前面分支未命中。 */
            exit_fork_votes = fork_clear_ticks = 0;  /* 计算并保存出口分叉确认票数。 */
            if (route != LOWER_OUT || !loop_exit_armed) fork_phase = WAIT_REAR_FORK;  /* 任一条件成立时，设置分叉阶段，取值为WAIT_REAR_FORK。 */
        }
        junction = !rejoining && !leaving_loop && (route == LOWER_OUT || crossing_armed) && route != FINISH_BLOCK && route != LOWER_IN &&
            route != LOWER_FIRST && route != LOWER_CLEAR &&
            (route == LOWER_OUT ?
                exit_fork_seen :
                (cross_pattern || (route != START_X && route != RETURN_X &&
                 (groups & (groups - 1u)) && (mask & 0x11u))));  /* 按条件选择两个候选值之一，写入junction。 */
        /* 每次穿越后须走离交点。同一交点上的分簇、短单线、再次全黑
         * 可能连续出现；这些变化不能替代到下一个路口的行程。 */
        if (route == UPPER_IN && !crossing && !connector_line_seen) {  /* 所列条件同时成立时。 */
            if (single_line && (physical_mask & 4u) && !(physical_mask & 17u) &&
                output_left > 0 && output_right > 0) {  /* 所列条件同时成立时。 */
                if (++connector_line_ticks >= 10u) connector_line_seen = 1;  /* 检查经过的节拍是否满足时间限制，将连接段黑线已检测标志置为1。 */
            } else connector_line_ticks = 0;  /* 前面分支未命中，清零或复位连接段黑线拍数。 */
        }
        /* R5 只等待入口，R6 走离入口后才等待出口。左右次序不决定方向。 */
        if (route == UPPER_IN || route == UPPER_OUT || loop_tail) {  /* 任一条件成立时。 */
            uint8_t allow = !crossing && !leaving_loop && !rejoining &&
                crossing_armed && !obstacle_nearby &&
                (route == UPPER_OUT || loop_tail || connector_line_seen);  /* 计算并保存allow。 */
            junction = 0;  /* 清零或复位junction。 */
            if (!allow) x_enabled = 0;  /* allow为零时，清零或复位交点采样模式。 */
            else if (!x_enabled) {  /* 前面分支未命中，交点采样模式为零时。 */
                consumed_x = x_events;  /* 设置主循环已处理的交点序号，取值为中断确认交点的次数。 */
                x_enabled = route == UPPER_IN ? X_ENTRY : X_EXIT;  /* 设置交点采样模式，取值为按条件选择两个候选值之一。 */
            } else if (consumed_x != x_events) {  /* 前面分支未命中，主循环已处理的交点序号不等于中断确认交点的次数时。 */
                diagonal_cross = 1;  /* 将diagonal_cross置为1。 */
                x_enabled = 0;  /* 清零或复位交点采样模式。 */
            }
        } else x_enabled = 0;  /* 前面分支未命中，清零或复位交点采样模式。 */
        /* R6 lasts at most one second. A timer is not proof of an X:
         * keep tracking the current curve instead of forcing straight wheels. */
        if (route == UPPER_OUT && !diagonal_cross &&
            (g_control_ticks - crossing_start) * CONTROL_PERIOD_MS >= 1000u) {  /* 所列条件同时成立时。 */
            route = RETURN_X;  /* 设置当前赛道路段，取值为返程。 */
            loop_tail = 1;  /* 将等待真实小圈出口标志置为1。 */
            ring_event = "R7 SEEK   ";  /* 计算并保存OLED路线提示。 */
            junction = junction_votes = 0;  /* 计算并保存junction。 */
            crossing = leaving_loop = exit_guard = 0;  /* 计算并保存正在穿越交点。 */
            crossing_armed = 1;  /* 将允许计入下一路口置为1。 */
            departed_ticks = sweep_bits = clear_count = 0;  /* 计算并保存离开上个路口的窄线拍数。 */
            junction_origin_mm = g_car.odom.distance_mm;  /* 设置junction_origin_mm，取值为距离毫米。 */
        }
        if (route == RETURN_X && !return_ready)  /* 所列条件同时成立时。 */
            junction = 0;  /* 清零或复位junction。 */
        /* 下方十字仍允许最近五拍三次见线，环岛使用独立的出口判断。 */
        junction_votes = (uint8_t)(((junction_votes << 1) | junction) & 31u);  /* 左移到对应位再参与计算，写入junction_votes。 */
        target = junction_votes & (junction_votes - 1u);  /* 计算并保存本阶段目标值。 */
        if (diagonal_cross ||
            (route == START_X && center_to_black && !rejoining && !crossing && crossing_armed) ||
            (transverse && !rejoining && route == RETURN_X && !crossing) ||
            (junction && (route == LOWER_OUT || (target & (target - 1u))))) {  /* 所列条件同时成立时。 */
            junction_votes = 0;  /* 清零或复位junction_votes。 */
            if (route == START_X) route = LOWER_FIRST;  /* 当前赛道路段等于起点后的十字时，设置当前赛道路段，取值为下环第一分叉。 */
            else if (route == LOWER_OUT) route = UPPER_IN;  /* 前面分支未命中，当前赛道路段等于下环内部时，设置当前赛道路段，取值为连接段。 */
            /* A late X is still the upper loop exit, never the finish crossing. */
            else if (loop_tail) loop_tail = 0;  /* 前面分支未命中，等待真实小圈出口标志非零时，清零或复位等待真实小圈出口标志。 */
            else route++;  /* 前面分支未命中，当前赛道路段加一。 */
            departed_ticks = sweep_bits = 0;  /* 计算并保存离开上个路口的窄线拍数。 */
            if (route == FINISH_BLOCK) {  /* 当前赛道路段等于终点路段时。 */
                missing = 0;  /* 清零或复位丢线标志。 */
                goto publish_wheels;  /* 跳到publish_wheels统一执行后续处理。 */
            }
            junction_origin_mm = g_car.odom.distance_mm;  /* 设置junction_origin_mm，取值为距离毫米。 */
            if (route == UPPER_OUT) {  /* 当前赛道路段等于交叉小圈时。 */
                bend_trim = 0;  /* 清零或复位短时保留的弯道差速。 */
                ring_event = "R6 LOOP   ";  /* 计算并保存OLED路线提示。 */
            }
            if (route == RETURN_X) {  /* 当前赛道路段等于返程时。 */
                ring_event = "R7 RETURN ";  /* 计算并保存OLED路线提示。 */
            }
            if (route == UPPER_IN) {  /* 当前赛道路段等于连接段时。 */
                /* 预判出口的两拍已逐渐收小差速。接续实际发送值，不能再读旧圆弧的满差速。 */
                if (g_car.pace.valid_motion) {
                    previous_left = output_left = g_car.pace.left;
                    previous_right = output_right = g_car.pace.right;
                }
                exit_last_offset = 0; exit_line_tick = g_control_ticks;
                exit_front_blank_ticks = 0;  /* 清零或复位exit_front_blank_ticks。 */
                exit_seek_ticks = exit_seek_center = 0;  /* 计算并保存exit_seek_ticks。 */
                /* 本拍就交给出口选线，防止继续沿着圆弧的左侧支路加力。 */
                physical_mask = tangent_line(physical_mask, exit_branch);
                mask = physical_mask;  /* 设置选出的支路线形，取值为前排滤波后的黑线位图。 */
                single_line = physical_mask != 0u && physical_mask != 14u && physical_mask != 10u;
                sensor_select(&g_car.sensor, mask);  /* 从当前位图计算线位、偏差和丢线标志。 */
                ring_event = "RING OUT  ";  /* 计算并保存OLED路线提示。 */
                last_exit_fork_mm = connector_start = connector_motion_mm = g_car.odom.distance_mm;  /* 计算并保存上次出口分叉毫米。 */
                connector_motion_tick = g_control_ticks;  /* 设置连接段运动时刻，取值为累计控制拍数。 */
                connector_line_seen = connector_line_ticks = 0;  /* 计算并保存连接段黑线已检测标志。 */
                exit_side_ticks = 0; exit_side = 0; lower_exit_steer = 0;  /* 清零或复位出口侧向拍数，清零或复位出口侧向，清零或复位下环出口转向量。 */
                exit_heading_side = exit_heading_votes = 0;  /* 计算并保存出口航向侧向。 */
            }
            loop_entered = loop_clear = loop_exit_armed = 0;  /* 计算并保存loop_entered。 */
            crossing = 1;  /* 将正在穿越交点置为1。 */
            crossing_armed = 0;  /* 清零或复位允许计入下一路口。 */
            crossing_start = g_control_ticks;  /* 设置本次穿越起始拍，取值为累计控制拍数。 */
            entry_centered = 0;  /* 清零或复位入口居中确认。 */
            crossed_straight_ticks = 0;  /* 清零或复位crossed_straight_ticks。 */
            clear_count = 0;  /* 清零或复位离开确认计数。 */
            corner = 0;  /* 清零或复位急弯锁定方向。 */
            corner_count = 0;  /* 清零或复位连续急弯证据。 */
            missing = 0;  /* 清零或复位丢线标志。 */
            found_count = 0;  /* 清零或复位found_count。 */
            wide = 0;  /* 清零或复位宽黑区标志。 */
            exit_guard = 0;  /* 清零或复位出弯防误判保护。 */
            curve_memory = arc_steer = last_steer = 0;  /* 计算并保存环内曲率记忆。 */
            direction = 0;  /* 清零或复位最近纠偏方向。 */
            pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
        }
        if (crossing) {  /* 正在穿越交点非零时。 */
            elapsed = (g_control_ticks - crossing_start) * CONTROL_PERIOD_MS;  /* 计算并保存已用时间。 */
            /* 从急转切进十字时，轮速斜坡可能仍在反转内轮。
             * 两侧命令都向前、且差值收小时才开始计算有效直行时间。 */
            if (output_left > 0 && output_right > 0 && abs_i16(output_left - output_right) <= 20) {  /* 所列条件同时成立时。 */
                if (crossed_straight_ticks < CROSS_FORWARD_MS / CONTROL_PERIOD_MS) crossed_straight_ticks++;  /* 检查经过的节拍是否满足时间限制，crossed_straight_ticks加一。 */
            } else crossed_straight_ticks = 0;  /* 前面分支未命中，清零或复位crossed_straight_ticks。 */
            if (crossed_straight_ticks >= CROSS_FORWARD_MS / CONTROL_PERIOD_MS &&
                (mask & 0x04u) && !(mask & 0x11u)) ++clear_count;  /* 所列条件同时成立时，离开确认计数加一。 */
            else clear_count = 0;  /* 前面分支未命中，清零或复位离开确认计数。 */
            /* 连续看到出口再解锁；无明确出口也只有限时直行。 */
            /* 入口防止追随支线。出口一旦前排恢复窄线，立即交回五路纠偏。 */
            if (route == UPPER_OUT) {  /* 当前赛道路段等于交叉小圈时。 */
                if (elapsed >= 50u && single_line && (mask & 14u) &&
                    !(physical_mask & 17u) && !(front_sample_now & 17u)) entry_centered++;  /* 所列条件同时成立时，入口居中确认加一。 */
                else entry_centered = 0;  /* 前面分支未命中，清零或复位入口居中确认。 */
            }
            if ((route == RETURN_X ? (single_line && physical_mask == front_sample_now) :
                 route == UPPER_OUT ? entry_centered >= 3u : clear_count >= 3u) ||
                (route == UPPER_OUT && elapsed >= 60u && single_line &&
                 (physical_mask == 2u || physical_mask == 8u) && physical_mask == front_sample_now) ||
                elapsed >= (route == UPPER_OUT ? 140u : route == RETURN_X ? 100u : CROSS_FORWARD_MAX_MS)) {  /* 所列条件同时成立时。 */
                crossing = 0;  /* 清零或复位正在穿越交点。 */
                clear_count = 0;  /* 清零或复位离开确认计数。 */
                exit_guard = route != UPPER_OUT && route != RETURN_X;  /* 计算并保存出弯防误判保护。 */
                exit_tick = g_control_ticks;  /* 设置出口时刻，取值为累计控制拍数。 */
                if (route == UPPER_IN) {  /* 当前赛道路段等于连接段时。 */
                    leaving_loop = 1;  /* 将出环对正阶段置为1。 */
                    exit_last_offset = 0;  /* 清零或复位出口上次偏移量。 */
                    exit_line_tick = g_control_ticks;  /* 设置出口黑线时刻，取值为累计控制拍数。 */
                    exit_centered = 0;  /* 清零或复位出口对正累计拍数。 */
                    exit_front_centered = 0;  /* 清零或复位出口前排居中确认。 */
                }
            }
        }
        if (crossing && route == UPPER_IN && physical_mask && !single_line)  /* 所列条件同时成立时。 */
            last_exit_fork_mm = g_car.odom.distance_mm;  /* 设置上次出口分叉毫米，取值为距离毫米。 */
        if (leaving_loop) {  /* 出环对正阶段非零时。 */
            /* 前排单线回中且中排也压住中间，持续确认后才重新开放选路。
             * 两排都没有可信位置时缩短盲行，由原丢线保护接手。 */
            uint8_t aligned = single_line && (mask & 4u) && mid_valid && abs_i16(mid_error) <= 50;  /* 计算并保存aligned。 */
            uint8_t release;  /* 声明release。 */
            /* 两排相隔120mm。已走离切点且前排只有中央见线时，
             * 允许中排全白的探头间隙；全黑或明确偏向一侧不能代替回中。 */
            if (route == UPPER_IN && sampled_mask == 4u && mid_mask == 0u &&
                g_car.odom.distance_mm - last_exit_fork_mm >= SENSOR_ROW_GAP_MM)  /* 所列条件同时成立时。 */
                aligned = 1;  /* 将aligned置为1。 */
            if (aligned) {  /* aligned非零时。 */
                if (exit_centered < 200u) exit_centered++;  /* 出口对正累计拍数小于200u时，出口对正累计拍数加一。 */
            } else exit_centered = 0;  /* 前面分支未命中，清零或复位出口对正累计拍数。 */
            /* 看原始五位，避免屏蔽外路后把分叉当单线。中排落后120mm，
             * 偏在探头间隙时也允许前排独立完成接管。 */
            if ((sampled_mask == 4u || sampled_mask == 6u || sampled_mask == 12u) &&
                !exit_seek_ticks && output_left > 0 && output_right > 0) {  /* 所列条件同时成立时。 */
                if (exit_front_centered < 100u) exit_front_centered++;  /* 出口前排居中确认小于100u时，出口前排居中确认加一。 */
            } else exit_front_centered = 0;  /* 前面分支未命中，清零或复位出口前排居中确认。 */
            /* 每次重新看到切点，从这里重新量车身离开分叉的距离。
             * 单纯时间到了不能把分叉交给普通急弯控制。 */
            if (physical_mask && !single_line) last_exit_fork_mm = g_car.odom.distance_mm;  /* 所列条件同时成立时，设置上次出口分叉毫米，取值为距离毫米。 */
            if (g_car.odom.distance_mm != connector_motion_mm) {  /* 距离毫米不等于连接段运动毫米时。 */
                connector_motion_mm = g_car.odom.distance_mm;  /* 设置连接段运动毫米，取值为距离毫米。 */
                connector_motion_tick = g_control_ticks;  /* 设置连接段运动时刻，取值为累计控制拍数。 */
            }
            release = exit_centered >= (mid_valid ? 10u : 25u) &&
                (g_car.odom.distance_mm - last_exit_fork_mm >= SENSOR_ROW_GAP_MM ||
                 (mid_valid && exit_centered >= 100u &&
                  g_control_ticks - connector_motion_tick >= 1000u / CONTROL_PERIOD_MS));  /* 按条件选择两个候选值之一，写入release。 */
            if ((exit_front_centered >= 100u && (!exit_branch || !g_car.pace.valid_motion)) ||
                (exit_front_centered >= 25u &&
                 g_car.odom.distance_mm - last_exit_fork_mm >= SENSOR_ROW_GAP_MM))  /* 所列条件同时成立时。 */
                release = 1;  /* 将release置为1。 */
            /* 丢线由下方连续空白计时统一处理，出岛耗时与丢线时长分别计算。 */
            if (release) {  /* release非零时。 */
                if (route == UPPER_IN) {  /* 当前赛道路段等于连接段时。 */
                    arc_steer = curve_memory = last_steer = 0;  /* 计算并保存平滑后的弧线转向量。 */
                    ring_event = "LINE OK   ";  /* 计算并保存OLED路线提示。 */
                    crossing_armed = 1;  /* 将允许计入下一路口置为1。 */
                    filter_old_entry = 1;  /* 将filter_old_entry置为1。 */
                    handoff_mm = g_car.odom.distance_mm;  /* 设置交接毫米，取值为距离毫米。 */
                    handoff_tick = g_control_ticks;  /* 设置交接时刻，取值为累计控制拍数。 */
                    speed_ticks = exit_centered < ARC_CENTER_TICKS ? exit_centered : ARC_CENTER_TICKS;  /* 设置加速进度，取值为按条件选择两个候选值之一。 */
                    pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
                }
                leaving_loop = 0;  /* 清零或复位出环对正阶段。 */
                exit_guard = 0;  /* 清零或复位出弯防误判保护。 */
            }
        }
        if (!crossing && !leaving_loop && !crossing_armed) {  /* 所列条件同时成立时。 */
            /* 上环入口和出口共用同一个X。刚穿过时中央可能在黑区内
             * 短暂露出，要沿单线向前走一段才允许再计这个交点。 */
            if (route == UPPER_OUT) {  /* 当前赛道路段等于交叉小圈时。 */
                /* 小圈急弯时内轮会反转。连续看见普通窄线即可累计离口证据；
                 * 短暂漏线逐拍扣减，累计离开入口后才接受反向序列。 */
                if (single_line && (output_left > 0 || output_right > 0)) {  /* 所列条件同时成立时。 */
                    if (clear_count < 40u) clear_count++;  /* 离开确认计数小于40u时，离开确认计数加一。 */
                    if (clear_count >= 40u ||
                        (clear_count >= 12u && g_car.odom.distance_mm-junction_origin_mm >= 200u))  /* 所列条件同时成立时。 */
                        crossing_armed = 1;  /* 将允许计入下一路口置为1。 */
                } else if (clear_count) clear_count--;  /* 前面分支未命中，离开确认计数非零时，离开确认计数减一。 */
            } else if (single_line && output_left > 0 && output_right > 0 && !(mask & 0x11u)) {  /* 前面分支未命中，所列条件同时成立时。 */
                if (++clear_count >= 8u) crossing_armed = 1;  /* 求出判断式，非零才执行分支，将允许计入下一路口置为1。 */
            } else clear_count = 0;  /* 前面分支未命中，清零或复位离开确认计数。 */
        }
        if (route == UPPER_IN && (crossing || leaving_loop)) {  /* 所列条件同时成立时。 */
            /* 切点时前排先走上直线，车身仍在圆弧内。没有双轮运动证据时
             * 按中间三路和持续的同侧线纠偏，有证据时跟随已选择的出口支路。 */
            tangent_guard = g_car.odom.distance_mm - connector_start < SENSOR_ROW_GAP_MM &&
                            (g_control_ticks - crossing_start) * CONTROL_PERIOD_MS < 1000u;
            if (exit_branch) {
                int16_t front = physical_mask ? g_car.sensor.error : exit_last_offset;
                int16_t body = mid_valid ? mid_error : 0;
                int16_t wanted;

                /* 两排误差的差值反映航向。刚过分叉时前排左支和中排右偏
                 * 仍可能来自旧圆弧，先让车身走过半个排距，再放开这两个方向。 */
                if (!physical_mask && !front) body = 0;
                if (g_car.odom.distance_mm - connector_start < SENSOR_ROW_GAP_MM / 2u) {
                    if (front < 0) front = 0;
                    if (body > 0) body = 0;
                }
                if (physical_mask) exit_last_offset = front;
                wanted = (int16_t)((body - 3 * front) / 7);
                if (wanted > 48) wanted = 48;
                if (wanted < -48) wanted = -48;
                if (!physical_mask && exit_front_blank_ticks >= 120u / CONTROL_PERIOD_MS) {
                    /* 沿最后见线的一侧轻扫一次，再反向找线。下方还有丢线时限。 */
                    int16_t nudge = front < 0 ? 22 : -22;
                    wanted = exit_front_blank_ticks < 340u / CONTROL_PERIOD_MS ? nudge : -nudge;
                }
                lower_exit_steer = approach_command(lower_exit_steer, wanted, 5, 5);
            } else {
                int16_t offset = 0;
                int8_t side = single_line && !(physical_mask & 4u) ?
                              ((physical_mask & 3u) ? -1 : 1) : 0;
                /* 没有可靠轮程，须有同侧连续读数或中排印证，避免追到左边旧弧。 */
                if (physical_mask == 12u) {
                    exit_side = 1;
                    exit_side_ticks = 2u;
                    offset = exit_last_offset = 50;
                    exit_line_tick = g_control_ticks;
                } else if (side) {  /* 前面分支未命中，侧向非零时。 */
                    if (side != exit_side) {  /* 侧向不等于出口侧向时。 */
                        exit_side_ticks = 0;  /* 清零或复位出口侧向拍数。 */
                        exit_last_offset = 0; /* 换侧待确认期间，短白不能恢复旧侧转向。 */
                    }
                    exit_side = side;  /* 设置出口侧向，取值为侧向。 */
                    if (exit_side_ticks < 20u) exit_side_ticks++;  /* 出口侧向拍数小于20u时，出口侧向拍数加一。 */
                    /* 左二可能仍压着旧圆弧。只有中排也持续偏左才采纳左转。 */
                    if ((side > 0 || (!tangent_guard && mid_valid && mid_error <= -75)) &&
                        (exit_side_ticks >= 8u ||
                        (exit_side_ticks >= 3u && exit_last_offset * side > 0) ||
                        (exit_side_ticks >= 3u && mid_valid && side * mid_error >= 75))) {  /* 所列条件同时成立时。 */
                        offset = g_car.sensor.error;  /* 设置偏移量，取值为偏差。 */
                        exit_last_offset = offset;  /* 设置出口上次偏移量，取值为偏移量。 */
                        exit_line_tick = g_control_ticks;  /* 设置出口黑线时刻，取值为累计控制拍数。 */
                    }
                } else {  /* 前面分支未命中。 */
                    exit_side_ticks = 0;  /* 清零或复位出口侧向拍数。 */
                    if (physical_mask & 4u) {  /* 按位检查指定信号，依据结果决定是否执行。 */
                        exit_last_offset = 0;  /* 清零或复位出口上次偏移量。 */
                        exit_line_tick = g_control_ticks;  /* 设置出口黑线时刻，取值为累计控制拍数。 */
                    } else if (!physical_mask && mid_valid && abs_i16(mid_error) <= 50)  /* 前面分支未命中，所列条件同时成立时。 */
                        offset = 0;  /* 清零或复位偏移量。 */
                    else if (!physical_mask &&
                               (g_control_ticks - exit_line_tick) * CONTROL_PERIOD_MS <= 120u)  /* 前面分支未命中，所列条件同时成立时。 */
                        offset = exit_last_offset;  /* 设置偏移量，取值为出口上次偏移量。 */
                }
                {
                    int16_t wanted = STEER_SIGN * offset / (abs_i16(offset) >= 100 ? 4 : 6);
                    int16_t step = offset ? 4 : 8;
                    /* 方向连续五拍相同，才用前后位置差修正车头朝向。 */
                    int8_t heading_side = 0;  /* 清零或复位航向侧向。 */
                    if (!tangent_guard && mid_valid && single_line && physical_mask != 6u &&
                        (physical_mask != 2u || offset < 0) && (physical_mask & 14u) &&
                        abs_i16(offset - mid_error) > 50) {  /* 所列条件同时成立时。 */
                        int16_t heading = STEER_SIGN * (offset - mid_error) / 5;  /* 计算并保存航向。 */
                        heading_side = heading > 0 ? 1 : -1;  /* 设置航向侧向，取值为按条件选择两个候选值之一。 */
                        if (exit_heading_side != heading_side) exit_heading_votes = 0;  /* 出口航向侧向不等于航向侧向时，清零或复位出口航向确认票数。 */
                        if (exit_heading_votes < 5u) exit_heading_votes++;  /* 出口航向确认票数小于5u时，出口航向确认票数加一。 */
                        if (heading > 24) heading = 24;  /* 航向超过24时，设置航向，取值为24。 */
                        if (heading < -24) heading = -24;  /* 求出判断式，非零才执行分支，计算并保存航向。 */
                        if (exit_heading_votes >= 5u) wanted += heading;  /* 出口航向确认票数达到或超过5u时，wanted累加右侧增量。 */
                    } else exit_heading_votes = 0;  /* 前面分支未命中，清零或复位出口航向确认票数。 */
                    exit_heading_side = heading_side;  /* 设置出口航向侧向，取值为航向侧向。 */
                    if (abs_i16(offset) >= 100) {  /* 求出判断式，非零才执行分支。 */
                        if (wanted > 36) wanted = 36;  /* wanted超过36时，设置wanted，取值为36。 */
                        if (wanted < -36) wanted = -36;  /* 求出判断式，非零才执行分支，计算并保存wanted。 */
                    } else {  /* 前面分支未命中。 */
                        if (wanted > 26) wanted = 26;  /* wanted超过26时，设置wanted，取值为26。 */
                        if (wanted < -26) wanted = -26;  /* 求出判断式，非零才执行分支，计算并保存wanted。 */
                    }
                    lower_exit_steer = approach_command(lower_exit_steer, wanted, step, step);
                }
            }
            steer = lower_exit_steer;
            direct_steer = 1;  /* 将direct_steer置为1。 */
            /* 切点有可信线时与正常对线速度接续，同时放大差速以保持曲率。 */
            if (ramp_room && crossing && !exit_seek_ticks && physical_mask && !obstacle_nearby && !approach_object) {
                base = BASE_SPEED_ALIGN;
                steer = steer * BASE_SPEED_ALIGN / LOOP_ALIGN_SPEED;
            } else base = crossing ? LOOP_ALIGN_SPEED : BASE_SPEED_ALIGN;  /* 先以低速穿过切点，离开时再逐拍提速。 */
            /* 车头已经沿出口直线、两排同时居中时，平稳衔接下一段。
             * 侧线干扰、无中央线或开始寻线时仍用原来的低速。 */
            if (crossing && !exit_seek_ticks && physical_mask == 4u && front_sample_now == 4u &&
                mid_valid && abs_i16(mid_error) <= 50 && !obstacle_nearby && !approach_object)
                base = BASE_SPEED_ALIGN;  /* 两排都已对正，可以提前用离开切点的速度。 */
            /* 双排连续对正即可边验证离开切点边提速。 */
            if (leaving_loop && exit_centered && !obstacle_nearby)  /* 所列条件同时成立时。 */
                base += ramp_room ? (exit_centered < 40u ? exit_centered : 40u) * 2 :
                                    (exit_centered < 20u ? exit_centered : 20u) * 4;  /* 左右轮平均速度目标累加右侧增量。 */
            /* 离线后继续等速前推会越走越远。先以小前进量沿最近确认的
             * 偏移纠正；连续无前排反馈后交还给正常丢线回扫。 */
            if (!physical_mask && !exit_seek_ticks) {  /* 所列条件同时成立时。 */
                base = exit_branch ? BASE_SPEED_ALIGN : ARC_INNER_MIN / 2;
                if (exit_front_blank_ticks < 255u) exit_front_blank_ticks++;  /* exit_front_blank_ticks小于255u时，exit_front_blank_ticks加一。 */
                /* 中排仍居中时允许前排短暂跨过探头间隙，最长420ms。 */
                if (exit_front_blank_ticks * CONTROL_PERIOD_MS >=
                    (exit_branch ? 650u : (mid_valid && abs_i16(mid_error) <= 50 ? 420u : 180u))) {
                    /* 切点后仍是直线。普通丢线回扫可能按入环方向左转，
                     * 因此继续由出口控制两轮，给车头一次有限的接线机会。 */
                    ring_event = "EXIT SEEK ";  /* 计算并保存OLED路线提示。 */
                    exit_seek_ticks = 1;  /* 将exit_seek_ticks置为1。 */
                    exit_seek_center = 0;  /* 清零或复位exit_seek_center。 */
                    gap_memory_valid = 0;  /* 清零或复位gap_memory_valid。 */
                }
            } else exit_front_blank_ticks = 0;  /* 前面分支未命中，清零或复位exit_front_blank_ticks。 */
            if (exit_seek_ticks) {  /* exit_seek_ticks非零时。 */
                /* 两侧旧圆弧不能重启计时。缓慢沿切线推进，只有明确的
                 * 右二单线才小幅向右修正，中央重新见线即收回差速。 */
                base = ARC_INNER_MIN;  /* 设置左右轮平均速度目标，取值为ARC_INNER_MIN。 */
                steer = physical_mask == 8u ? STEER_SIGN * 12 : 0;
                /* 已选中直线、前排恰好全白。中排近中心时抵消车尾偏角，
                 * 否则小幅向出口侧回扫。仍受下方的找线时限约束。 */
                if (exit_branch && !physical_mask) {
                    if (mid_valid && abs_i16(mid_error) <= 50) steer = mid_error / 2;
                    else steer = -16;
                }
                lower_exit_steer = steer;  /* 设置下环出口转向量，取值为左右轮半差速。 */
                exit_last_offset = 0;  /* 清零或复位出口上次偏移量。 */
                if (single_line && ((physical_mask & 4u) ||
                    (exit_branch && (physical_mask & 10u)))) exit_seek_center++;
                else exit_seek_center = 0;  /* 前面分支未命中，清零或复位exit_seek_center。 */
                if (exit_seek_center >= 3u) {  /* exit_seek_center达到或超过3u时。 */
                    exit_seek_ticks = exit_front_blank_ticks = 0;  /* 计算并保存exit_seek_ticks。 */
                    exit_line_tick = g_control_ticks;  /* 设置出口黑线时刻，取值为累计控制拍数。 */
                    ring_event = "RING OUT  ";  /* 计算并保存OLED路线提示。 */
                } else if (++exit_seek_ticks > 700u / CONTROL_PERIOD_MS) {  /* 前面分支未命中，检查经过的节拍是否满足时间限制。 */
                    fault = 1; /* 未接回中央，停车，不把旧左弧交给普通急转。 */
                }
            }
        } else if (crossing) {  /* 前面分支未命中，正在穿越交点非零时。 */
            if (route == UPPER_OUT || route == RETURN_X) {  /* 任一条件成立时。 */
                /* 直道提速后，在直穿期间逐拍衔接小圈速度。轻微斜入时每拍收20，
                 * 能在入口识别的前六拍拉齐两轮。偏差大或出口急需回正时仍用30。 */
                int16_t change = 30;
                if (previous_left >= SMALL_LOOP_SPEED && previous_right >= SMALL_LOOP_SPEED &&
                    abs_i16(previous_left - previous_right) <= 20)
                    change = 18;  /* 用直穿的几拍衔接 360 与 228，避免入小圈最后一拍骤降。 */
                else if (route == UPPER_OUT &&
                         abs_i16(previous_left - SMALL_LOOP_SPEED) <= 6 * CROSS_TURN_STEP &&
                         abs_i16(previous_right - SMALL_LOOP_SPEED) <= 6 * CROSS_TURN_STEP)
                    change = CROSS_TURN_STEP;
                /* 先消除差速，再把剩下的变化量分给平均速度。否则两个轮令
                 * 同时减少时，统一限速的系数会上升，实际差速反而增大。 */
                {
                    int16_t before = (previous_right - previous_left) / 2;
                    int16_t mean = (previous_right + previous_left) / 2;
                    steer = approach_command(before, 0, change, change);
                    change -= abs_i16(steer - before);
                    base = approach_command(mean, SMALL_LOOP_SPEED, change, change);
                    output_left = base - steer;
                    output_right = base + steer;
                }
                gap_memory_valid = 0;  /* 计算并保存gap_memory_valid。 */
                goto publish_wheels;  /* 跳到publish_wheels统一执行后续处理。 */
            }
            base = route == LOWER_FIRST ? pass_speed : LOOP_ALIGN_SPEED;  /* 设置左右轮平均速度目标，取值为按条件选择两个候选值之一。 */
            steer = 0;  /* 清零或复位左右轮半差速。 */
            if (elapsed >= CROSS_FORWARD_MS && single_line && !(mask & 4u)) {  /* 所列条件同时成立时。 */
                direct_steer=1;  /* 将direct_steer置为1。 */
                steer=STEER_SIGN*g_car.sensor.error/3;  /* 计算并保存左右轮半差速。 */
            }
            steer *= 2; /* 路口转向加倍，直穿时零差速仍为零。 */
            /* 前排穿过横线时保持两侧等速目标，出口确认后恢复航向修正。 */
            /* 保留真实上一拍的轮速，由输出斜坡逐步收掉差速。 */
        } else if (route == RETURN_X && !loop_tail && !physical_mask && mid_valid &&
                   (g_control_ticks-crossing_start)*CONTROL_PERIOD_MS < 850u) {  /* 前面分支未命中，所列条件同时成立时。 */
            /* Only bridge a front gap with the middle row. It cannot
             * confirm an exit or override a visible front stripe. */
            steer = STEER_SIGN * mid_error / 2;  /* 计算并保存左右轮半差速。 */
            base = SMALL_LOOP_SPEED;  /* 设置左右轮平均速度目标，取值为SMALL_LOOP_SPEED。 */
            direct_steer = 1;  /* 将direct_steer置为1。 */
            gap_memory_valid = 0;  /* 清零或复位gap_memory_valid。 */
        } else {  /* 前面分支未命中。 */
        /* 近直角证据：最外探头有效，对侧最外探头无效。
         * 允许B同时有效，防止B+外侧组合被最近位置算法忽略。
         * 连续确认后锁定，普通A/C修正不进入原地转向。 */
        candidate = ((g_car.sensor.raw & 0x01u) && !(g_car.sensor.raw & 0x10u)) ? -1 :  /* 按条件选择两个候选值之一，写入候选线位。 */
                    ((g_car.sensor.raw & 0x10u) && !(g_car.sensor.raw & 0x01u)) ? 1 : 0;  /* 仅右端见黑且左端未见黑时取1，否则取0。 */
        /* 进入宽黑区时一次性清掉旧转向；出去后的短窗口优先接中心线。 */
        if (!committing && g_car.sensor.active >= 4u && !fork) {  /* 所列条件同时成立时。 */
            if (!wide) {  /* 宽黑区标志为零时。 */
                arc_steer = 0;  /* 清零或复位平滑后的弧线转向量。 */
                last_steer = 0;  /* 清零或复位上次转向修正。 */
                direction = 0;  /* 清零或复位最近纠偏方向。 */
                pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
            }
            exit_guard = 1;  /* 将出弯防误判保护置为1。 */
            exit_tick = g_control_ticks;  /* 设置出口时刻，取值为累计控制拍数。 */
            wide = 1;  /* 将宽黑区标志置为1。 */
            wide_clear = 0;  /* 清零或复位宽线离开确认。 */
        } else if (wide) {  /* 前面分支未命中，宽黑区标志非零时。 */
            /* 4/5路黑之间的短暂跳变不重新触发左右急转。 */
            if (++wide_clear >= 3u) wide = 0;  /* 求出判断式，非零才执行分支，清零或复位宽黑区标志。 */
        }
        if ((g_control_ticks - exit_tick) * CONTROL_PERIOD_MS >= 180u)  /* 检查经过的节拍是否满足时间限制。 */
            exit_guard = 0;  /* 清零或复位出弯防误判保护。 */
        /* 下圆从直线左侧分出；相切时支线可能只扫到左内探头，
         * 尚未碰到最左探头。只在已通过起点十字后的指定路段使用。 */
        /* 第二个分叉允许探头间隙造成的短时漏读：最近五拍至少三拍
         * 符合双线特征，且当前仍可见左支，才实际锁定。 */
        inner_entry = 0;  /* 清零或复位内侧入环证据。 */
        if (route == LOWER_IN && crossing_armed && !exit_guard && !wide)  /* 所列条件同时成立时。 */
            inner_entry = ring_fork_seen(&entry_votes, split_left, physical_mask & 3u);
        else entry_votes = 0;  /* 前面分支未命中，清零或复位入口确认票数。 */
        if (route == LOWER_IN) candidate = inner_entry ? -1 : 0;  /* 当前赛道路段等于下环入口时，设置候选线位，取值为按条件选择两个候选值之一。 */
        follow_center = exit_guard && (g_car.sensor.raw & 0x04u) &&
                        g_car.sensor.active < 4u;  /* 计算并保存follow_center。 */
        if (follow_center || wide || (!crossing_armed && exit_guard))  /* 所列条件同时成立时。 */
            candidate = 0;  /* 清零或复位候选线位。 */
        /* 上环是X形交点，沿车头方向穿过即可进环/出环；禁止在这里
         * 把中央与单侧外探头的组合锁成原地旋转。 */
        on_loop = route == LOWER_OUT;  /* 计算并保存下环循迹标志。 */
        if (!on_loop || missing || corner || wide) curve_memory = 0;  /* 任一条件成立时，清零或复位环内曲率记忆。 */
        /* 环内分支不能另锁一个入弯方向；持续的单簇外沿误差在下方单独处理。 */
        if (on_loop || (fork && route != LOWER_IN)) candidate = 0;  /* 所列条件同时成立时，清零或复位候选线位。 */
        if (route == LOWER_FIRST || route == LOWER_CLEAR) candidate = 0;  /* 任一条件成立时，清零或复位候选线位。 */
        if (fork && route == LOWER_IN && candidate > 0) candidate = 0;  /* 所列条件同时成立时，清零或复位候选线位。 */
        /* 分叉按路线选；单簇黑线持续落在最外沿则是位置误差。
         * 环内也要允许找回中央。用原始滤波位图，避免把选线后的
         * 分叉残片误判为真正的单线外沿。 */
        /* 下圆两个切点之间仍走普通差速纠偏，但不锁原地急转；
         * 否则外探头先压线会占住 corner，随后成立的入口投票无法接管。 */
        if (route != LOWER_FIRST && route != LOWER_CLEAR && route != LOWER_IN &&
            crossing_armed && !exit_guard && single_line && mask) {  /* 所列条件同时成立时。 */
            if (physical_mask == 1u || physical_mask == 3u) candidate = -1;  /* 任一条件成立时，计算并保存候选线位。 */
            if (physical_mask == 16u || physical_mask == 24u) candidate = 1;  /* 任一条件成立时，将候选线位置为1。 */
        }
        /* 前排选择支路；中排全黑不能否决前排已确认的急转方向。 */
        if (rejoining) candidate = 0; /* 交接时先用普通差速把前排收回中央。 */
        if (!corner) {  /* 急弯锁定方向为零时。 */
            if (candidate && candidate == corner_candidate) {  /* 所列条件同时成立时。 */
                if (corner_count < ARC_OUTER_TICKS) corner_count++;  /* 连续急弯证据小于ARC_OUTER_TICKS时，连续急弯证据加一。 */
            } else { corner_candidate = candidate; corner_count = candidate ? 1u : 0u; }  /* 前面分支未命中，设置候选转弯方向，取值为候选线位，设置连续急弯证据，取值为按条件选择两个候选值之一。 */
            /* B与外沿同时看到支线时保留快速选路；单侧外沿先沿弧追线。 */
            if (corner_count >= (inner_entry ? 1u : (fork ? 3u : (!on_loop && route!=LOWER_IN && single_line && (physical_mask==1u || physical_mask==16u) ? 3u : ARC_OUTER_TICKS)))) {  /* 所列条件同时成立时。 */
                corner = candidate;  /* 设置急弯锁定方向，取值为候选线位。 */
                branch_lock = fork || inner_entry;  /* 计算并保存分叉转向锁定。 */
                entry_crossed_center = opposite_ticks = 0u;  /* 新弯道不继承上次的中央读数。 */
                branch_turn_ticks = 0;  /* 清零或复位分支转向拍数。 */
                if (branch_lock && route == LOWER_IN) {  /* 所列条件同时成立时。 */
                    ring_event = "RING IN   ";  /* 计算并保存OLED路线提示。 */
                    lower_entry_tick = g_control_ticks;  /* 设置下环入口时刻，取值为累计控制拍数。 */
                    lower_entry_mm = g_car.odom.distance_mm;  /* 设置下环入口毫米，取值为距离毫米。 */
                    lower_entry_inner = (uint32_t)at8236_encoder_total(AT8236_CH_FL);  /* 计算并保存下环入口内侧。 */
                    lower_entry_outer = (uint32_t)at8236_encoder_total(AT8236_CH_FR);  /* 计算并保存下环入口外侧。 */
                    /* 记下入圆瞬间两前轮计数，之后只用它们的差值判断转角。 */
                    lower_entry_frame = at8236_encoder_frame();  /* 读取有效反馈帧序号，写入下环入口帧。 */

                    route = LOWER_OUT;  /* 设置当前赛道路段，取值为下环内部。 */
                    loop_entered = 1;  /* 将loop_entered置为1。 */
                    loop_exit_armed = loop_clear = 0;  /* 计算并保存loop_exit_armed。 */
                }
                left_old_line = 0;  /* 清零或复位左原始黑线。 */
                direction = candidate;  /* 设置最近纠偏方向，取值为候选线位。 */
                corner_since = g_control_ticks; turn_white_ticks = 0;  /* 设置开始急弯的节拍，取值为累计控制拍数，清零或复位turn_white_ticks。 */
                inner_votes = 0;  /* 清零或复位内侧确认票数。 */
                inner_side = 0;  /* 清零或复位内侧侧向。 */
                corner_center = 0;  /* 清零或复位回中确认拍数。 */
                /* 保留实际上一轮输出，由末端斜率限制逐渐转入旋转。
                 * 清零软件历史不会立刻停住电机，反而使下一条命令突跳。 */
            }
        }
        /* 全黑优先进入宽区通过，避免沿用旧急转计时而误触发停车。
         * 保留last_steer作为入口方向；离开宽区后重新根据探头纠偏。 */
        if (wide) {  /* 宽黑区标志非零时。 */
            corner = 0;  /* 清零或复位急弯锁定方向。 */
            corner_count = 0;  /* 清零或复位连续急弯证据。 */
            corner_candidate = 0;  /* 清零或复位候选转弯方向。 */
            missing = 0;  /* 清零或复位丢线标志。 */
            found_count = 0;  /* 清零或复位found_count。 */
        }
        /* 普通直角和小圈后的返程弯单独控制。分叉、环岛和避障沿用原策略。 */
        road_curve = !branch_lock && !on_loop && !loop_tail && !fork &&
            !obstacle_nearby && !rejoining && !filter_old_entry &&
            (route == START_X || route == UPPER_IN || route == RETURN_X);  /* 计算并保存普通弯道标志。 */
        if (corner) {  /* 急弯锁定方向非零时。 */
            if (!physical_mask) turn_white_ticks++; else turn_white_ticks = 0;  /* 前排滤波后的黑线位图为零时，turn_white_ticks加一，前面分支未命中，清零或复位turn_white_ticks。 */
            if (!(g_car.sensor.raw & 0x04u)) left_old_line = 1;  /* 按位检查指定信号，依据结果决定是否执行，将左原始黑线置为1。 */
            /* 转动至少100ms后，B稳定且外侧释放即可回到循迹。
             * 不再要求B曾完全离线，避免连续弯道B一直有效时无法退出。 */
            /* 等斜坡输出建立朝向圆内的差速后才累计确认时间。 */
            if (branch_lock && corner * (output_left - output_right) >= BASE_SPEED_ALIGN * (int)AVOID_TRACK_MM / LOWER_RING_RADIUS_MM - 8) {  /* 所列条件同时成立时。 */
                if (branch_turn_ticks < BRANCH_TURN_TICKS) branch_turn_ticks++;  /* 分支转向拍数小于BRANCH_TURN_TICKS时，分支转向拍数加一。 */
            } else branch_turn_ticks = 0;  /* 前面分支未命中，清零或复位分支转向拍数。 */
            /* 切点的中排居中也可能是原直线。至少走完一段左弧，再用
             * 中央探头离线后重获线、或入口双探头收窄到单中央来确认。 */
            if ((!branch_lock || ((left_old_line || mask == 0x04u) &&
                 branch_turn_ticks >= BRANCH_TURN_TICKS &&
                 (g_control_ticks - corner_since) >= LOWER_COMMIT_TICKS)) &&
                (g_control_ticks - corner_since) * CONTROL_PERIOD_MS >= 100u &&
                (g_car.sensor.raw & 0x04u) && !(g_car.sensor.raw & 0x11u) &&
                (!road_curve || physical_mask == 4u) && !leaving_entry) {
                if (corner_center < TURN_CENTER_CONFIRM) corner_center++;  /* 回中确认拍数小于TURN_CENTER_CONFIRM时，回中确认拍数加一。 */
            } else corner_center = 0;  /* 前面分支未命中，清零或复位回中确认拍数。 */
            /* 黑线在内探头与中央之间时，中央可能一直不亮。使用未经选支的
             * 前排位图，同侧内探头近几拍反复见线即可交回连续差速循迹。 */
            if (physical_mask == 2u || physical_mask == 8u) {  /* 任一条件成立时。 */
                int8_t side = physical_mask == 2u ? -1 : 1;  /* 设置侧向，取值为按条件选择两个候选值之一。 */
                if (inner_side != side) inner_votes = 0;  /* 内侧侧向不等于侧向时，清零或复位内侧确认票数。 */
                inner_side = side;  /* 设置内侧侧向，取值为侧向。 */
                if (inner_votes < 8u) inner_votes += 2u;  /* 内侧确认票数小于8u时，内侧确认票数累加右侧增量。 */
            } else if (!physical_mask && inner_votes) inner_votes--;  /* 前面分支未命中，所列条件同时成立时，内侧确认票数减一。 */
            else inner_votes = 0;  /* 前面分支未命中，清零或复位内侧确认票数。 */
            /* 已经完成最短入环转向、且沿单线从中间扫到对侧，说明车头转过量。
             * 解除的是强制左转，路线仍留在环内。单独最右路和分叉没有解锁权。 */
            if (branch_lock && route == LOWER_OUT && !loop_exit_armed && single_line &&
                physical_mask == 4u && branch_turn_ticks) entry_crossed_center = 1u;
            if (branch_lock && entry_crossed_center && single_line && physical_mask == 8u) {
                if (opposite_ticks < 5u) opposite_ticks++;
            } else opposite_ticks = 0u;
            /* 低速过连续同向弯，外沿入弯后可能长时间只压在内侧探头。
             * 双轮在前进且已跟到同侧内探头，就把方向交还给普通弧线纠偏。
             * 不重置故障计时器来掩盖原地打转，分叉锁定时也不能提前退出。 */
            if ((road_curve && single_line && inner_side == corner && inner_votes >= 6u &&
                 (physical_mask == 2u || physical_mask == 8u) && g_car.pace.valid_motion &&
                 output_left > 0 && output_right > 0 &&
                 g_control_ticks - corner_since >= 650u / CONTROL_PERIOD_MS) ||
                (branch_lock && opposite_ticks >= 5u && branch_turn_ticks >= BRANCH_TURN_TICKS &&
                 g_control_ticks - corner_since >= LOWER_COMMIT_TICKS) ||
                corner_center >= TURN_CENTER_CONFIRM ||
                (!leaving_entry && (!road_curve || inner_side != corner) && inner_votes >= 6u && (physical_mask == 2u || physical_mask == 8u) &&
                 (g_control_ticks - corner_since) >=
                    (branch_lock ? LOWER_COMMIT_TICKS : 150u / CONTROL_PERIOD_MS) &&
                 (!branch_lock || (left_old_line && inner_side == corner)))) {  /* 所列条件同时成立时。 */
                corner = 0;  /* 清零或复位急弯锁定方向。 */
                corner_count = 0;  /* 清零或复位连续急弯证据。 */
                missing = 0;  /* 清零或复位丢线标志。 */
                wide = 0;  /* 清零或复位宽黑区标志。 */
                found_count = 0;  /* 清零或复位found_count。 */
                /* 下圆入口交接时仍在弧上，应让下一拍继续随左线纠偏。 */
                exit_guard = !branch_lock;  /* 设置出弯防误判保护，取值为分叉转向锁定取反。 */
                exit_tick = g_control_ticks;  /* 设置出口时刻，取值为累计控制拍数。 */
                if (!on_loop && !branch_lock) speed_ticks = 0;  /* 重新积累居中证据。 */
                arc_steer = branch_lock ? (output_right - output_left) / 2 : 0;  /* 按条件选择两个候选值之一，写入平滑后的弧线转向量。 */
                last_steer = (int16_t)((int32_t)arc_steer * 256 / AXLE_STEER_GAIN_Q8);  /* 计算并保存上次转向修正。 */
                pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
            } else if (turn_white_ticks >= 2000u / CONTROL_PERIOD_MS || (g_control_ticks - corner_since) >= TURN_TIMEOUT_TICKS) {  /* 前面分支未命中，任一条件成立时。 */
                fault = 2; /* 急转超时，不是终点 */
            }
        }
        if (corner) {  /* 急弯锁定方向非零时。 */
            base = 0; /* 左右等幅反向，避免向前分量削弱内侧反转命令。 */
            steer = (int16_t)(-corner * PIVOT_TURN_SPEED);  /* 计算并保存左右轮半差速。 */
            /* 下圆与主线相切，先让两侧轮都向前滚入弧线。若探头一直
             * 未确认回线，再交给原来的限幅旋转及超时保护。 */
            if (!branch_lock) {  /* 分叉转向锁定为零时。 */
                /* 普通弯优先滚动转向，最外侧持续压线才需要原地转向。 */
                if (road_curve && single_line && (physical_mask & 14u) && !(physical_mask & 17u)) {  /* 所列条件同时成立时。 */
                    /* 轮距150、半径150时，理想半轮差为基速的一半。
                     * 内侧仍偏线时补偿，双探头过渡时收小，回中后逐拍卸力。 */
                    base = CONNECTOR_CURVE_SPEED;  /* 设置左右轮平均速度目标，取值为CONNECTOR_CURVE_SPEED。 */
                    direct_steer = 1;  /* 将direct_steer置为1。 */
                    if (physical_mask == 4u) {  /* 前排滤波后的黑线位图等于4u时。 */
                        int16_t arc = (int16_t)(base * (int)AVOID_TRACK_MM / (2 * CORNER_RADIUS_MM));  /* 计算并保存arc。 */
                        /* 只延续已经形成的转向。黑线移到另一侧时立即交还探头。 */
                        steer = -corner * arc * ((int)TURN_CENTER_CONFIRM - corner_center) / (int)TURN_CENTER_CONFIRM;  /* 计算并保存左右轮半差速。 */
                    }
                    else {  /* 前面分支未命中。 */
                        steer = (int16_t)(base * (int)AVOID_TRACK_MM / (2 * CORNER_RADIUS_MM));  /* 计算并保存左右轮半差速。 */
                        if (!(physical_mask & 4u)) steer += steer / 2;  /* 按位检查指定信号，依据结果决定是否执行，左右轮半差速累加右侧增量。 */
                        /* 普通弯增加25%轮差，保留内轮前进量，避免靠锁死内轮拐弯。 */
                        rolling_corner = 1;  /* 将普通弯滚动转向置为1。 */
                        steer = steer * ROAD_DIFF_PERCENT / 100;  /* 计算并保存左右轮半差速。 */
                        if (steer > base - ROAD_INNER_MIN) base = steer + ROAD_INNER_MIN;  /* 求出判断式，非零才执行分支，计算并保存左右轮平均速度目标。 */
                        if (physical_mask & 8u) steer = -steer;  /* 按位检查指定信号，依据结果决定是否执行，计算并保存左右轮半差速。 */
                    }
                } else if ((mask & 4u) && !(mask & 17u)) { base=ARC_INNER_MIN; steer=0; }  /* 前面分支未命中，所列条件同时成立时，设置左右轮平均速度目标，取值为ARC_INNER_MIN，清零或复位左右轮半差速。 */
                else if (!on_loop && single_line && abs_i16(g_car.sensor.error)==100) {  /* 前面分支未命中，所列条件同时成立时。 */
                    base = route == UPPER_IN && !obstacle_nearby && !rejoining ? CONNECTOR_CURVE_SPEED : BASE_SPEED_ALIGN; direct_steer=1;  /* 设置左右轮平均速度目标，取值为按条件选择两个候选值之一，将direct_steer置为1。 */
                    steer=(int16_t)((g_car.sensor.error<0?1:-1)*base*(int)AVOID_TRACK_MM*3/(4*CORNER_RADIUS_MM));  /* 计算并保存左右轮半差速。 */
                }
                else if (single_line && g_car.sensor.error != 0) {  /* 前面分支未命中，所列条件同时成立时。 */
                    corner = g_car.sensor.error < 0 ? -1 : 1;  /* 设置急弯锁定方向，取值为按条件选择两个候选值之一。 */
                    direction = corner;  /* 设置最近纠偏方向，取值为急弯锁定方向。 */
                    steer = -corner * (abs_i16(g_car.sensor.error) <= 100 ?
                                      CENTER_APPROACH_STEER : (on_loop ? PIVOT_TURN_SPEED : (road_curve && route != RETURN_X ? 105 : 92)));  /* 按条件选择两个候选值之一，写入左右轮半差速。 */
                }
            } else if (leaving_entry || g_control_ticks - corner_since < LOWER_ROLL_TICKS ||
                       (route == LOWER_OUT && g_car.pace.valid_motion &&
                        split_left && g_car.odom.distance_mm - lower_entry_mm < 40u &&
                        g_control_ticks - corner_since < 1500u / CONTROL_PERIOD_MS)) {
                /* 低速时700ms可能尚未越过分叉。只在编码器仍报告运动、
                 * 分叉仍在车头时续用滚动转向，最长1.5秒，原有失线保护继续工作。 */
                base = BASE_SPEED_ALIGN;  /* 设置左右轮平均速度目标，取值为BASE_SPEED_ALIGN。 */
                direct_steer=1;  /* 将direct_steer置为1。 */
                steer = -corner * (LOWER_ENTRY_HALF_DIFF + (leaving_entry && (physical_mask & 1u) ? 12 : 0));
            }
            /* 长时间全白可能已扫过黑线，在原有两秒时限内回扫一次。 */
            if (!physical_mask && turn_white_ticks >=
                1650u / CONTROL_PERIOD_MS) {  /* 所列条件同时成立时。 */
                base = 0;  /* 清零或复位左右轮平均速度目标。 */
                steer = corner * CENTER_APPROACH_STEER;  /* 计算并保存左右轮半差速。 */
            }
            last_steer = steer;  /* 设置上次转向修正，取值为左右轮半差速。 */
        } else {  /* 前面分支未命中。 */
        /* 仅在出岛后的普通路段补查被三拍多数滤波漏掉的窄线。
         * 同一探头在40ms内两次见黑且中排仍居中，才可提前退出搜索。
         * 不改路口识别使用的位图，避免把单个噪声点当成分叉。 */
        if (!missing) {
            connector_probe = 0;
            connector_seen_tick = g_control_ticks;
        }
        if (route == UPPER_IN && (missing || g_car.sensor.lost) && !filter_old_entry &&
            !rejoining && !obstacle_nearby && mid_valid && abs_i16(mid_error) <= 50 &&
            (!physical_mask || physical_mask == front_sample_now)) {
            uint8_t probe = front_sample_now;
            if (probe && !(probe & (probe - 1u))) {
                if (connector_probe == probe && g_control_ticks - connector_seen_tick <= 40u/CONTROL_PERIOD_MS) {
                    sensor_select(&g_car.sensor,probe);
                    direction = probe == 4u ? 0 : (probe & 3u) ? -1 : 1;
                    found_count = TURN_CENTER_CONFIRM - 1u;
                }
                connector_probe = probe;
                connector_seen_tick = g_control_ticks;
            } else if (probe) connector_probe = 0;
        } else connector_probe = 0;
        if (g_car.sensor.lost) {
            if (!missing) {
                missing = 1;
                missing_since = g_control_ticks;
            }
            found_count = 0;
        } else if (missing) {
            if (++found_count >= TURN_CENTER_CONFIRM) {  /* 求出判断式，非零才执行分支。 */
                missing = 0;  /* 清零或复位丢线标志。 */
                found_count = 0;  /* 清零或复位found_count。 */
                pid_reset_state(&g_car.pid);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
                /* 回线不清零轮速；下面的斜率限制平滑接回巡航。 */
            }
        }

        if (missing) {  /* 丢线标志非零时。 */
            elapsed = (g_control_ticks - missing_since) * CONTROL_PERIOD_MS;  /* 计算并保存已用时间。 */
            if (elapsed >= LINE_LOST_TIMEOUT_MS) fault = 1;  /* 已用时间达到或超过LINE_LOST_TIMEOUT_MS时，将锁存故障号置为1。 */
            if (!g_car.sensor.lost) {  /* 丢线状态为零时。 */
                /* 重获线的第一拍就使用新方向，确认期间低速，不继续沿旧方向旋转。 */
                base = ARC_INNER_MIN;  /* 设置左右轮平均速度目标，取值为ARC_INNER_MIN。 */
                steer = (int16_t)(STEER_SIGN * g_car.sensor.error / 10);  /* 计算并保存左右轮半差速。 */
            } else if (on_loop && elapsed < 240u) {  /* 前面分支未命中，所列条件同时成立时。 */
                /* 先收前进量，保留前排最后一次有效偏差的方向。回线确认
                 * 期间根据新误差减小转向，避免刚扫到黑线又转过去。 */
                int16_t side = direction;  /* 设置侧向，取值为最近纠偏方向。 */
                if (!side) side = route == LOWER_OUT ? -1 : 1;  /* 侧向为零时，设置侧向，取值为按条件选择两个候选值之一。 */
                base = ARC_INNER_MIN;  /* 设置左右轮平均速度目标，取值为ARC_INNER_MIN。 */
                steer = (int16_t)(-side * 10);  /* 计算并保存左右轮半差速。 */
            } else if (elapsed < 100u) {  /* 前面分支未命中，已用时间小于100u时。 */
                /* 短于100ms的探头间隙保持当前轮速，避免每次漏检都减速再加速。 */
                hold_output = 1;  /* 将保持标志输出置为1。 */
                base = (int16_t)((output_left + output_right) / 2);  /* 计算并保存左右轮平均速度目标。 */
                steer = (int16_t)((output_right - output_left) / 2);  /* 计算并保存左右轮半差速。 */
            } else if (elapsed < 300u) {  /* 前面分支未命中，已用时间小于300u时。 */
                base = LOST_SEARCH_SPEED / 2;  /* 计算并保存左右轮平均速度目标。 */
                steer = direction ? (int16_t)(-direction * TRACK_STEER_LIMIT) : last_steer;  /* 按条件选择两个候选值之一，写入左右轮半差速。 */
            } else {  /* 前面分支未命中。 */
                base = 0;  /* 清零或复位左右轮平均速度目标。 */
                /* 有方向记忆则保持；无方向时有限时左右扫描，不声称知道线在哪。 */
                /* 出岛后直角弯可能已转过头。先沿最近方向找，再反扫，
                 * 总计仍受两秒丢线限制，其他路线保持原来的行为。 */
                if (route == UPPER_IN && !rejoining && !obstacle_nearby && direction &&
                    elapsed >= 950u && g_control_ticks - connector_seen_tick > 150u / CONTROL_PERIOD_MS)
                    steer = (int16_t)(direction * PIVOT_TURN_SPEED);
                else steer = direction ? (int16_t)(-direction * PIVOT_TURN_SPEED) :  /* 按条件选择两个候选值之一，写入左右轮半差速。 */
                    (int16_t)((((elapsed - 300u) / 400u) & 1u) ?
                              -PIVOT_TURN_SPEED : PIVOT_TURN_SPEED);  /* 借助符号选择原地转向方向。 */
            }
        } else if (wide) {  /* 前面分支未命中，宽黑区标志非零时。 */
            /* 沿进入宽区之前的转向低速通过；不强制直走，也不积累PID。 */
            base = BASE_SPEED_CURVE;  /* 设置左右轮平均速度目标，取值为BASE_SPEED_CURVE。 */
            steer = last_steer;  /* 设置左右轮半差速，取值为上次转向修正。 */
            /* 宽区只缓慢向前走弧线，不在缺少位置证据时原地打圈。 */
            /* 后面还会放大差速。限制最终差速，保证宽区两侧均向前。 */
            target = (int16_t)((int32_t)base * 128 / AXLE_STEER_GAIN_Q8);  /* 计算并保存本阶段目标值。 */
            if (steer > target) steer = target;  /* 左右轮半差速超过本阶段目标值时，设置左右轮半差速，取值为本阶段目标值。 */
            if (steer < -target) steer = -target;  /* 求出判断式，非零才执行分支，计算并保存左右轮半差速。 */
        } else {  /* 前面分支未命中。 */
            magnitude = inner_speed ? 0 : abs_i16(g_car.sensor.error);  /* 按条件选择两个候选值之一，写入magnitude。 */
            /* 两个相邻内探头常同时压住直线；中排居中时允许平稳恢复基础速度。 */
            if (!on_loop && !fork && mid_valid && abs_i16(mid_error) <= 50 &&
                (physical_mask == 6u || physical_mask == 12u)) magnitude = 0;  /* 所列条件同时成立时，清零或复位magnitude。 */
            if (magnitude > 200) magnitude = 200;  /* magnitude超过200时，设置magnitude，取值为200。 */
            /* 误差越大前进越慢，但外探头有线时仍走弧线，不立即反转。 */
            /* 仅在稳定连接段允许根据中排补偿方向，不再额外提高前进量。 */
            connector_trim = (route == UPPER_IN && g_car.odom.distance_mm - connector_start >= 30u &&
                           connector_line_seen &&
                           (g_car.odom.distance_mm - connector_start < CONNECTOR_FAST_MM || physical_mask == 4u) &&
                           (g_control_ticks - connector_motion_tick) * CONTROL_PERIOD_MS < 5000u) &&
                          (inner_speed || mask == 4u || mask == 6u || mask == 12u) &&
                          !exit_guard && !obstacle_nearby;
            base = (int16_t)(TRACK_REFERENCE_SPEED -
                (int32_t)(TRACK_REFERENCE_SPEED - BASE_SPEED_CURVE) * magnitude / 200);  /* 计算并保存左右轮平均速度目标。 */
            target = (int16_t)(BASE_SPEED_ALIGN +
                (int32_t)(TRACK_REFERENCE_SPEED - BASE_SPEED_ALIGN) * speed_ticks / ARC_CENTER_TICKS);  /* 计算并保存本阶段目标值。 */
            if (base > target) base = target;  /* 左右轮平均速度目标超过本阶段目标值时，设置左右轮平均速度目标，取值为本阶段目标值。 */
            if (route == UPPER_IN && connector_line_seen && single_line && !exit_guard &&
                !fork && !rejoining && !obstacle_nearby && base < CONNECTOR_CURVE_SPEED)  /* 所列条件同时成立时。 */
                base = CONNECTOR_CURVE_SPEED;  /* 设置左右轮平均速度目标，取值为CONNECTOR_CURVE_SPEED。 */
            /* 圆弧即使短暂只亮中央也不能按长直线提速。 */
                if (on_loop && base > RING_CRUISE_SPEED) base = RING_CRUISE_SPEED;
            if (rejoining) {  /* 避障交接保护标志非零时。 */
                connector_trim = 0;
                if (base > BASE_SPEED_ALIGN) base = BASE_SPEED_ALIGN;  /* 左右轮平均速度目标超过BASE_SPEED_ALIGN时，设置左右轮平均速度目标，取值为BASE_SPEED_ALIGN。 */
            }
            /* 前排预判弯道，中排反馈底盘横向位置；只在普通循迹融合。 */
            target = g_car.sensor.error;  /* 设置本阶段目标值，取值为偏差。 */
            /* 入口中心和单侧外沿同时压线：确认支路期间先轻微对准，
             * 出口则优先中心，避免同一条外沿立即再次锁定急转。 */
            if (follow_center) target = 0;  /* follow_center非零时，清零或复位本阶段目标值。 */
            else if (candidate && (g_car.sensor.raw & 0x04u))  /* 前面分支未命中，所列条件同时成立时。 */
                target = 50 * candidate;  /* 计算并保存本阶段目标值。 */
            /* 小偏差给小差速，大偏差允许更紧的弧线。目标直接使用最终轮速
             * 单位；若先按base限制差速再给两轮补速，外探头压线反而转得更缓。 */
            steer = STEER_SIGN * pid_step(&g_car.pid, target) / 2;  /* 计算并保存左右轮半差速。 */
            if (on_loop && !follow_center) {  /* 所列条件同时成立时。 */
                curve_memory += STEER_SIGN * target;  /* 环内曲率记忆累加右侧增量。 */
                if (curve_memory > LOOP_BIAS_LIMIT * 256) curve_memory = LOOP_BIAS_LIMIT * 256;  /* 求出判断式，非零才执行分支，计算并保存环内曲率记忆。 */
                if (curve_memory < -LOOP_BIAS_LIMIT * 256) curve_memory = -LOOP_BIAS_LIMIT * 256;  /* 求出判断式，非零才执行分支，计算并保存环内曲率记忆。 */
            } else curve_memory = 0;  /* 前面分支未命中，清零或复位环内曲率记忆。 */
            steer += STEER_SIGN * target / 5 + curve_memory / 256;  /* 左右轮半差速累加右侧增量。 */
            if (!rejoining && route != LOWER_FIRST && route != LOWER_CLEAR && route != LOWER_IN &&
                single_line && (physical_mask == 2u || physical_mask == 8u))  /* 所列条件同时成立时。 */
                /* 15mm 横向修正、120mm 两排间距，按小角度圆弧估算附加差速。 */
                steer += (physical_mask == 2u ? 1 : -1) *
                         (base * (int)AVOID_TRACK_MM * 15 / (SENSOR_ROW_GAP_MM * SENSOR_ROW_GAP_MM)); /* 左二或右二单独压线时加强纠偏。 */
            /* 普通橡胶轮由同侧前后轮一起转向。两排位置之差近似反映车头
             * 与线的夹角。例如前排居中、中排见左线，车头已朝左，要小幅向右回正。 */
            if (target == 0) steer = curve_memory / 256;  /* 本阶段目标值等于0时，计算并保存左右轮半差速。 */
            if (route != LOWER_IN && route != LOWER_CLEAR && route != LOWER_FIRST &&
                middle_usable && single_line && !inner_entry && !exit_guard && !fork) {  /* 所列条件同时成立时。 */
                int16_t correction = STEER_SIGN * (target - middle_position) / 6;  /* 计算并保存修正量。 */
                /* 前后两排横向交错半格，中央探头间的小差异不值得来回修正。 */
                if (abs_i16(target - middle_position) <= SENSOR_ERROR_SCALE / 2) correction = 0;  /* 求出判断式，非零才执行分支，清零或复位修正量。 */
                if (past && mid_valid && middle_position)  /* 所列条件同时成立时。 */
                    correction += STEER_SIGN * (past->error - middle_position) / 16;  /* 修正量累加右侧增量。 */
                if (correction > MID_HEADING_LIMIT) correction = MID_HEADING_LIMIT;  /* 修正量超过MID_HEADING_LIMIT时，设置修正量，取值为MID_HEADING_LIMIT。 */
                if (correction < -MID_HEADING_LIMIT) correction = -MID_HEADING_LIMIT;  /* 求出判断式，非零才执行分支，计算并保存修正量。 */
                steer += correction;  /* 左右轮半差速累加右侧增量。 */
                if (target && steer * (STEER_SIGN * target) < 0) steer = 0;  /* 所列条件同时成立时，清零或复位左右轮半差速。 */
            }
            magnitude = ((route == LOWER_OUT ? RING_REFERENCE_SPEED : TRACK_REFERENCE_SPEED) - ARC_INNER_MIN) / 2;  /* 按条件选择两个候选值之一，写入magnitude。 */
            if (!rejoining && !obstacle_nearby && (on_loop || abs_i16(target) >= 150)) {  /* 所列条件同时成立时。 */
                steer = steer * (route == LOWER_OUT ? 28 : 25) / 8;  /* 按条件选择两个候选值之一，写入左右轮半差速。 */
                magnitude = (magnitude + magnitude / 4) * 15 / 8;  /* 计算并保存magnitude。 */
            }
            /* 直线附近，中排仍居中时压低前排小偏差的差速，避免来回跨线。 */
            if (!on_loop && !fork && !rejoining && single_line && mid_valid &&
                abs_i16(mid_error) <= 50 && abs_i16(target) <= 100 && !exit_guard &&
                (connector_trim || arc_steer * steer < 0) && !obstacle_nearby)  /* 所列条件同时成立时。 */
                steer = steer * 2 / 3;  /* 计算并保存左右轮半差速。 */
            if (steer > magnitude) steer = magnitude;  /* 左右轮半差速超过magnitude时，设置左右轮半差速，取值为magnitude。 */
            if (steer < -magnitude) steer = -magnitude;  /* 求出判断式，非零才执行分支，计算并保存左右轮半差速。 */
            /* 同侧连续纠偏时平滑差速；黑线换侧时保持原来的快速响应。 */
            if (arc_steer * steer > 0 && !on_loop && !fork && !rejoining)  /* 所列条件同时成立时。 */
                arc_steer = (2 * arc_steer + steer) / 3;  /* 计算并保存平滑后的弧线转向量。 */
            else arc_steer = (arc_steer + steer) / 2;  /* 前面分支未命中，计算并保存平滑后的弧线转向量。 */
            steer = arc_steer;  /* 设置左右轮半差速，取值为平滑后的弧线转向量。 */
            direct_steer = 1;  /* 将direct_steer置为1。 */
            if (g_car.sensor.error > PID_DEAD_ZONE) direction = 1;  /* 偏差超过PID_DEAD_ZONE时，将最近纠偏方向置为1。 */
            if (g_car.sensor.error < -PID_DEAD_ZONE) direction = -1;  /* 求出判断式，非零才执行分支，计算并保存最近纠偏方向。 */
            last_steer = (int16_t)((int32_t)steer * 256 / AXLE_STEER_GAIN_Q8);  /* 计算并保存上次转向修正。 */
            /* A、AB、C、BC分别表示黑线落在左内侧或右内侧的一组相邻探头。
             * 前排有清晰弧线时才加速；支路线型、出口保护期单独处理。 */
            ordinary_arc = !inner_entry && !exit_guard && !fork && (arc_steer != 0 || g_car.sensor.error != 0);  /* 计算并保存ordinary_arc。 */
        }
        }
        }
        if (fault) stop = 1;  /* 锁存故障号非零时，将停轮请求置为1。 */
    }

    /* 只记清晰窄线对应的实际轮令。全白后短暂沿原曲率通过探头间隙；
     * 状态机仍逐拍运行，近障、终点和故障照常优先接管。 */
    if (physical_mask || stop || state != RUN_LINEFOLLOW || obstacle_nearby) {  /* 任一条件成立时。 */
        gap_memory_valid = !stop && state == RUN_LINEFOLLOW && !obstacle_nearby &&
                           single_line && !crossing && !leaving_loop && !wide;  /* 计算并保存gap_memory_valid。 */
        gap_line_tick = g_control_ticks;  /* 设置间隙黑线时刻，取值为累计控制拍数。 */
    }
    /* 路线状态决定本拍轮令归谁控制。下环出口虽已推进到连接段，
     * 穿线和对正期间仍属环岛。上交点第二次穿越同理。 */
    if (state == RUN_FINISH) zone = ZONE_FINISH;  /* 运行阶段等于已停车到达时，设置当前轮速控制区域，取值为ZONE_FINISH。 */
    else if (route == LOWER_OUT || (route == UPPER_IN && (crossing || leaving_loop)))  /* 前面分支未命中，所列条件同时成立时。 */
        zone = ZONE_RING;  /* 设置当前轮速控制区域，取值为ZONE_RING。 */
    else if ((crossing && route != LOWER_FIRST) || leaving_loop) zone = ZONE_JUNCTION;  /* 前面分支未命中，所列条件同时成立时，设置当前轮速控制区域，取值为ZONE_JUNCTION。 */
    else if (corner) zone = ZONE_CORNER;  /* 前面分支未命中，急弯锁定方向非零时，设置当前轮速控制区域，取值为ZONE_CORNER。 */
    else zone = ZONE_CRUISE;  /* 前面分支未命中，设置当前轮速控制区域，取值为ZONE_CRUISE。 */
    if (zone != previous_zone) {  /* 当前轮速控制区域不等于previous_zone时。 */
        gap_memory_valid = 0;  /* 清零或复位gap_memory_valid。 */
        previous_zone = zone;  /* 设置previous_zone，取值为当前轮速控制区域。 */
    }
    /* Only the front X event clears loop_tail, never elapsed time or
     * a centered line. The R6 timer changes the display phase only. */
    small_loop = (route == UPPER_OUT || loop_tail) && state == RUN_LINEFOLLOW &&
                 !crossing && !leaving_loop && !rejoining && !obstacle_nearby &&
                 !hold_output && !missing && physical_mask && !fault;  /* 计算并保存小圈控速标志。 */
    if (rear_arc_hold && route == LOWER_OUT && !stop && !fault) {
            /* 从中间三路暂时看不清圆弧时保持原曲率。 */
            base = RING_CRUISE_SPEED;
            steer = base * AVOID_TRACK_MM / (2u * LOWER_RING_RADIUS_MM);
        direct_steer = 1;
        hold_output = gap_memory_valid = 0;
    } else if (route == LOWER_OUT && physical_mask &&
        ((fork_phase == CLEAR_REAR_FORK && (!(physical_mask & 3u) || (physical_mask & 16u))) ||
         ((!single_line || physical_mask == 4u) &&
          (fork_phase == CLEAR_REAR_FORK || ring_noise_hold || (loop_exit_armed && !near_lower_tangent)))) &&
        !stop && !rejoining && !obstacle_nearby) {  /* 所列条件同时成立时。 */
        /* 有黑线但方向不明时，按圆弧给出最小轮差。全白交给原有的
         * 短时轮速记忆和丢线保护，不能把刚才的右纠偏强制改成左转。 */
            int16_t arc_trim = RING_CRUISE_SPEED * AVOID_TRACK_MM / (2u * LOWER_RING_RADIUS_MM);
            base = RING_CRUISE_SPEED;
        if ((physical_mask & 16u) && fork_phase == CLEAR_REAR_FORK) steer = arc_trim;
        else if (!direct_steer || steer < arc_trim) steer = arc_trim;
        direct_steer = 1;  /* 将direct_steer置为1。 */
        hold_output = 0;
        /* 已允许找出口但仍是中央单线时，不要无故擦掉上一拍的跟弧记忆。
         * 真正出现路口或干扰时仍禁止拿原差速盲走。 */
        if (fork_phase != WAIT_REAR_FORK || ring_noise_hold || !single_line)
            gap_memory_valid = 0;  /* 后方干扰线和确认切点附近均不沿用旧弧度。 */
    }
    if (stop) {  /* 停轮请求非零时。 */
        output_left = 0;  /* 清零或复位左轮输出指令。 */
        output_right = 0; /* 停车不使用缓慢减速，保护优先 */
        base = 0;  /* 清零或复位左右轮平均速度目标。 */
        steer = 0;  /* 清零或复位左右轮半差速。 */
        if (fault || state == RUN_FINISH) signal_led_on();  /* 任一条件成立时，点亮低电平有效的指示灯。 */
    } else if (!crossing && !leaving_loop && !physical_mask && gap_memory_valid &&
               (g_control_ticks - gap_line_tick) * CONTROL_PERIOD_MS <=
                   (route == LOWER_OUT && loop_exit_armed ? 40u : 200u)) {  /* 前面分支未命中，所列条件同时成立时。 */
        /* 沿用上一拍限幅前的轮令，后面仍统一检查低速上限和近障限制。 */
        base = (output_left + output_right) / 2;  /* 计算并保存左右轮平均速度目标。 */
        steer = (output_right - output_left) / 2;  /* 计算并保存左右轮半差速。 */
    } else {  /* 前面分支未命中。 */
        /* 先放大差速再平滑，避免单周期变化被驱动层再次放大。 */
        if (!hold_output && !direct_steer)  /* 所列条件同时成立时。 */
            steer = (int16_t)((int32_t)steer * AXLE_STEER_GAIN_Q8 / 256);  /* 计算并保存左右轮半差速。 */
        /* 差速例子：base=100、steer=20 时，左轮目标 80、右轮 120，车头向左。
         * 两侧都是 100 时直走；
         * base 为 0 时两侧可以反向，让车原地转头。 */
        left = (int16_t)(base - steer);  /* 计算并保存左侧轮速目标。 */
        right = (int16_t)(base + steer);  /* 计算并保存右侧轮速目标。 */
        if (hold_output) { left = output_left; right = output_right; }  /* 保持标志输出非零时，设置左侧轮速目标，取值为左轮输出指令，设置右侧轮速目标，取值为右轮输出指令。 */
        /* 同比例缩放，保留左右比例；单独截断会改变弯道曲率。 */
        magnitude = abs_i16(left);  /* 取绝对值，比较偏差大小时忽略方向，写入magnitude。 */
        if (abs_i16(right) > magnitude) magnitude = abs_i16(right);  /* 求出判断式，非零才执行分支，取绝对值，比较偏差大小时忽略方向，写入magnitude。 */
        target = corner ? CORNER_WHEEL_LIMIT : (missing && !hold_output ? SEARCH_WHEEL_LIMIT : TRACK_SPEED_LIMIT);  /* 按条件选择两个候选值之一，写入本阶段目标值。 */
        if (direct_steer && !corner && !missing) target = inner_speed && ordinary_arc ? TRACK_SPEED_LIMIT : TRACK_REFERENCE_SPEED;  /* 所列条件同时成立时，设置本阶段目标值，取值为按条件选择两个候选值之一。 */
        switch (zone) {  /* 按当前值分派到对应的 case 分支。 */
        case ZONE_RING:  /* 处理ZONE_RING。 */
            /* 后方短干扰只隔离方向，保持圆弧滚动。超出保护窗口后恢复找线限速。 */
            target = corner ? BRANCH_WHEEL_LIMIT :
                     (missing && !rear_arc_hold) ? SEARCH_WHEEL_LIMIT : RING_REFERENCE_SPEED;  /* 设置本阶段目标值，取值为按条件选择两个候选值之一。 */
            break;  /* 退出本层循环或选择结构。 */
        case ZONE_JUNCTION:  /* 处理ZONE_JUNCTION。 */
            target = TRACK_REFERENCE_SPEED + 35;  /* 计算并保存本阶段目标值。 */
            break;  /* 退出本层循环或选择结构。 */
        case ZONE_CORNER:  /* 处理ZONE_CORNER。 */
            target = rolling_corner ? 380 : (road_curve && route != RETURN_X ? 320 : CORNER_WHEEL_LIMIT);  /* 设置本阶段目标值，取值为按条件选择两个候选值之一。 */
            break;  /* 退出本层循环或选择结构。 */
        default:  /* 处理未列出的取值。 */
            break;  /* 退出本层循环或选择结构。 */
        }

        /* 普通弯道盲转时，左右反向的平均轮令约为零，常规前进限速对它无效。
         * 按轮距和标定系数把找线角速度限制在约 1 rad/s。两侧等比例缩放，
         * 已看到内侧窄线时仍保留原来的滚动转弯。人工急停与避障不走这里。 */
        if (road_curve && (corner || missing) && (route == UPPER_IN || route == RETURN_X) &&
            g_car.pace.gain_milli && (left < 0 || right < 0)) {
            int16_t scan_limit = (int16_t)(AVOID_TRACK_MM * 500u / g_car.pace.gain_milli);
            if (scan_limit < ARC_INNER_MIN) scan_limit = ARC_INNER_MIN;
            if (scan_limit < target) target = scan_limit;
        }
        if (magnitude > target) {  /* magnitude超过本阶段目标值时。 */
            left = (int16_t)((int32_t)left * target / magnitude);  /* 计算并保存左侧轮速目标。 */
            right = (int16_t)((int32_t)right * target / magnitude);  /* 计算并保存右侧轮速目标。 */
        }
        /* 下圆单簇已偏到外探头时允许内轮减速或反转，保住纠偏轮差。 */
        if (ordinary_arc && (zone == ZONE_RING || zone == ZONE_CRUISE) &&
            !(route == LOWER_OUT && single_line && (physical_mask & 17u))) {  /* 所列条件同时成立时。 */
            /* 给两侧补相同的前进量，优先保留左右速度差；外轮仍受总限幅。 */
            int16_t low = left < right ? left : right;  /* 设置low，取值为按条件选择两个候选值之一。 */
            int16_t lift = ARC_INNER_MIN - low;  /* 计算并保存lift。 */
            /* Tight arcs can use the available outer-wheel headroom. */
            if (zone == ZONE_RING) target = RING_REFERENCE_SPEED;  /* 当前轮速控制区域等于ZONE_RING时，设置本阶段目标值，取值为RING_REFERENCE_SPEED。 */
            /* Upper crossing loop needs the inner wheel to reverse on tight arcs. */

            if (lift > 0) {  /* lift超过0时。 */
                left += lift;  /* 左侧轮速目标累加右侧增量。 */
                right += lift;  /* 右侧轮速目标累加右侧增量。 */
                if (left > target) left = target;  /* 左侧轮速目标超过本阶段目标值时，设置左侧轮速目标，取值为本阶段目标值。 */
                if (right > target) right = target;  /* 右侧轮速目标超过本阶段目标值时，设置右侧轮速目标，取值为本阶段目标值。 */
            }
        }
        {
            /* 两只同侧轮共享速度目标。各自从同一原目标计算，助力不会叠加。
             * 离开转弯或恢复控制时，从新的观测窗口重新判断。 */
            if ((corner || ordinary_arc) && !hold_output && !missing) {  /* 所列条件同时成立时。 */
                uint32_t now = g_control_ticks, frame = at8236_encoder_frame();  /* 计算并保存当前控制拍。 */
                int16_t sent_l = g_car.pace.left, sent_r = g_car.pace.right;  /* 用上拍限速、平滑后的轮令判断堵转。 */
                int16_t rear_l = left, rear_r = right;  /* 计算并保存左后轮目标。 */
                int16_t limit = corner ? BRANCH_WHEEL_LIMIT + TURN_ASSIST_STEP : TRACK_REFERENCE_SPEED;  /* 设置上限，取值为按条件选择两个候选值之一。 */
                if (!previous_turn) sent_l = sent_r = 0;  /* 上次转向为零时，计算并保存sent_l。 */
                monitored_turn = 1;  /* 将monitored_turn置为1。 */
                /* 5..8 记录首先达到超时的通道 A..D，便于停车后查接线和轮轴。 */
                if (check_turn_wheel(AT8236_CH_FL, sent_l, &left, limit, now, frame)) fault = 5 + AT8236_CH_FL;  /* 按位检查指定信号，依据结果决定是否执行，计算并保存锁存故障号。 */
                else if (check_turn_wheel(AT8236_CH_RL, sent_l, &rear_l, limit, now, frame)) fault = 5 + AT8236_CH_RL;  /* 前面分支未命中，按位检查指定信号，依据结果决定是否执行，计算并保存锁存故障号。 */
                else if (check_turn_wheel(AT8236_CH_FR, sent_r, &right, limit, now, frame)) fault = 5 + AT8236_CH_FR;  /* 前面分支未命中，按位检查指定信号，依据结果决定是否执行，计算并保存锁存故障号。 */
                else if (check_turn_wheel(AT8236_CH_RR, sent_r, &rear_r, limit, now, frame)) fault = 5 + AT8236_CH_RR;  /* 前面分支未命中，按位检查指定信号，依据结果决定是否执行，计算并保存锁存故障号。 */
                if (fault) {  /* 锁存故障号非零时。 */
                    stop = 1;  /* 将停轮请求置为1。 */
                    left = right = output_left = output_right = 0;  /* 计算并保存左侧轮速目标。 */
                    base = steer = 0;  /* 计算并保存左右轮平均速度目标。 */
                    signal_led_on();  /* 点亮低电平有效的指示灯。 */
                } else {  /* 前面分支未命中。 */
                    if (abs_i16(rear_l) > abs_i16(left)) left = rear_l;  /* 求出判断式，非零才执行分支，设置左侧轮速目标，取值为左后轮目标。 */
                    if (abs_i16(rear_r) > abs_i16(right)) right = rear_r;  /* 求出判断式，非零才执行分支，设置右侧轮速目标，取值为右后轮目标。 */
                }
            }
        }
        if (!stop && !missing && !hold_output && !rejoining && !obstacle_nearby &&
            !(road_curve && corner) && !filter_old_entry && !exit_guard && single_line &&
            ((route == UPPER_OUT) ||
             ((zone == ZONE_CRUISE || zone == ZONE_CORNER) &&
              route != LOWER_FIRST && route != LOWER_CLEAR && route != LOWER_IN))) {  /* 所列条件同时成立时。 */
            int16_t extra = line_turn_ramp(physical_mask, g_control_ticks);  /* 随偏差持续时间增加纠偏力度，写入extra。 */
            int16_t limit = corner ? (road_curve && route != RETURN_X ? 320 : CORNER_WHEEL_LIMIT) : TRACK_SPEED_LIMIT;  /* 设置上限，取值为按条件选择两个候选值之一。 */
            if (extra) {  /* extra非零时。 */
                left -= extra;  /* 左侧轮速目标扣除右侧量。 */
                right += extra;  /* 右侧轮速目标累加右侧增量。 */
                if (left > limit) left = limit;  /* 左侧轮速目标超过上限时，设置左侧轮速目标，取值为上限。 */
                if (left < -limit) left = -limit;  /* 求出判断式，非零才执行分支，计算并保存左侧轮速目标。 */
                if (right > limit) right = limit;  /* 右侧轮速目标超过上限时，设置右侧轮速目标，取值为上限。 */
                if (right < -limit) right = -limit;  /* 求出判断式，非零才执行分支，计算并保存右侧轮速目标。 */
            }
        }
        /* Ordinary narrow lines only. Increase differential by 12.5%,
         * keeping the existing wheel ramps and excluding ring/avoidance. */
        if (!stop && !small_loop && zone == ZONE_CRUISE && single_line &&
            !hold_output && !missing && !exit_guard && !rejoining && !obstacle_nearby &&
            !filter_old_entry && !fork &&
            ((route == START_X && !g_car.avoid.completed) || route == UPPER_IN ||
            route >= RETURN_X) && physical_mask != 4u) {  /* 所列条件同时成立时。 */
            int16_t extra = (right - left) / 16;  /* 计算并保存extra。 */
            left -= extra;  /* 左侧轮速目标扣除右侧量。 */
            right += extra;  /* 右侧轮速目标累加右侧增量。 */
            if (left > TRACK_SPEED_LIMIT) left = TRACK_SPEED_LIMIT;  /* 左侧轮速目标超过TRACK_SPEED_LIMIT时，设置左侧轮速目标，取值为TRACK_SPEED_LIMIT。 */
            if (right > TRACK_SPEED_LIMIT) right = TRACK_SPEED_LIMIT;  /* 右侧轮速目标超过TRACK_SPEED_LIMIT时，设置右侧轮速目标，取值为TRACK_SPEED_LIMIT。 */
            if (left < -TRACK_SPEED_LIMIT) left = -TRACK_SPEED_LIMIT;  /* 求出判断式，非零才执行分支，计算并保存左侧轮速目标。 */
            if (right < -TRACK_SPEED_LIMIT) right = -TRACK_SPEED_LIMIT;  /* 求出判断式，非零才执行分支，计算并保存右侧轮速目标。 */
        }
        /* Remove excess forward demand before the wheel ramps so both
         * wheels have room to respond even at the return speed ceiling. */
        if (route >= RETURN_X && !loop_tail && !stop && !missing && !hold_output &&
            !obstacle_nearby && !rejoining && left + right > 2 * SMALL_LOOP_SPEED) {  /* 所列条件同时成立时。 */
            int16_t trim = (left + right) / 2 - SMALL_LOOP_SPEED;  /* 计算并保存微调量。 */
            left -= trim;  /* 左侧轮速目标扣除右侧量。 */
            right -= trim;  /* 右侧轮速目标扣除右侧量。 */
        }
        if (small_loop && !stop) {  /* 所列条件同时成立时。 */
            int16_t old = (output_right - output_left) / 2;  /* 计算并保存原始。 */
            int16_t limit = TRACK_SPEED_LIMIT - SMALL_LOOP_SPEED;  /* 计算并保存上限。 */
            int16_t diff = (right - left) * SMALL_LOOP_GAIN_PCT / 200;  /* 计算并保存半轮差。 */
            /* 一条线可能同时压住相邻探头。只有同侧有线且已经转动时，才记住弧度。
             * 0x03 表示左一、左二，0x18 表示右二、右一，0x04 是中央。 */
            if (single_line && !(physical_mask & 4u) && old &&
                ((old > 0 && (physical_mask & 3u)) || (old < 0 && (physical_mask & 24u)))) {  /* 所列条件同时成立时。 */
                /* 小圈内短暂回中最多保留 86 格，约为内侧探头目标 128 的三分之二。 */
                bend_trim = old;
                if (bend_trim > 86) bend_trim = 86;
                if (bend_trim < -86) bend_trim = -86;
                bend_tick = g_control_ticks;  /* 设置bend_tick，取值为累计控制拍数。 */
            }
            /* 对侧见线或转向已经换向时，清除旧弧度，防止下次回中误用。 */
            if (bend_trim * old <= 0 ||
                (bend_trim > 0 && (physical_mask & 24u) && !(physical_mask & 3u)) ||
                (bend_trim < 0 && (physical_mask & 3u) && !(physical_mask & 24u)))
                bend_trim = 0;
            if (bend_trim && (physical_mask & 4u) &&
                (physical_mask == 4u || (x_enabled == X_EXIT && exit_scan))) {
                /* 入口刚直穿时只短暂延续弧度。已经进入连续跟弧、车轮确实移动时，
                 * 中央见黑仍可能在弧上，慢慢卸掉旧差速。确认真正出口后跳过此段。 */
                uint32_t age = (g_control_ticks - bend_tick) * CONTROL_PERIOD_MS;
                uint32_t fade = loop_tail && g_car.pace.valid_motion ? 300u : 110u;
                if (age <= 130u) diff = bend_trim;
                else if (age < 130u + fade)
                    diff = (int32_t)bend_trim * (int32_t)(130u + fade - age) / (int32_t)fade;
                else diff = bend_trim = 0;
                if (abs_i16(diff) > abs_i16(old)) diff = old;  /* 回中只能放松，不能再加力。 */
            } else if (single_line) {  /* 前面分支未命中，单簇窄线标志非零时。 */
                if (physical_mask == 4u) {  /* 前排滤波后的黑线位图等于4u时。 */
                    diff = abs_i16(old) <= 5 ? 0 : old * 2 / 3;  /* 取绝对值，比较偏差大小时忽略方向，写入半轮差。 */
                } else {  /* 前面分支未命中。 */
                    int16_t side = (physical_mask & 3u) ? 1 : -1;  /* 按条件选择两个候选值之一，写入侧向。 */
                    int16_t demand = (physical_mask & 17u) ? 200 :  /* 按条件选择两个候选值之一，写入demand。 */
                                     (physical_mask & 4u) ? 76 : SMALL_LOOP_INNER_DIFF;  /* 看中央探头是否见黑来选定修正量。 */
                    if (side * diff > demand) demand += (side * diff - demand) / 4;  /* 求出判断式，非零才执行分支，demand累加右侧增量。 */
                    diff = side * demand;  /* 计算并保存半轮差。 */
                }
            }
            /* 只细化同侧内探头与回中的变化，急弯和换向仍要有足够响应。 */
            {
                int16_t step = single_line && !(physical_mask & 17u) && old * diff >= 0 ?
                               SMALL_LOOP_FINE_STEP : CROSS_TURN_STEP;
                diff = approach_command(old, diff, step, step);  /* 只限制半差速的变化量，保留最终纠偏能力。 */
            }
            if (diff > limit) diff = limit;  /* 半轮差超过上限时，设置半轮差，取值为上限。 */
            if (diff < -limit) diff = -limit;  /* 求出判断式，非零才执行分支，计算并保存半轮差。 */
            base = SMALL_LOOP_SPEED;  /* 设置左右轮平均速度目标，取值为SMALL_LOOP_SPEED。 */
            steer = diff;  /* 设置左右轮半差速，取值为半轮差。 */
            output_left = base - diff;  /* 计算并保存左轮输出指令。 */
            output_right = base + diff;  /* 计算并保存右轮输出指令。 */
        } else {  /* 前面分支未命中。 */
            uint8_t road_side = road_curve && corner && single_line ? physical_mask : 0;  /* 设置road_side，取值为按条件选择两个候选值之一。 */
            uint8_t connector = route == UPPER_IN && !crossing;  /* 计算并保存连接段。 */
            output_left = ramp_wheel(output_left, left, -1, corner, branch_lock,
                                     rolling_corner, road_side, connector);  /* 按内外轮和转弯方向平滑轮速，写入左轮输出指令。 */
            output_right = ramp_wheel(output_right, right, 1, corner, branch_lock,
                                      rolling_corner, road_side, connector);  /* 按内外轮和转弯方向平滑轮速，写入右轮输出指令。 */
        }
    }
    /* 靠近交点时先限制进入配速模块之前的基准轮令，减少交点切换时的突变。
     * 原始探头先于多数滤波看到宽线。即便交点投票尚未解锁，也先收速。 */
    if (route == UPPER_IN && !crossing && !leaving_loop) {  /* 所列条件同时成立时。 */
        uint32_t travel = g_car.odom.distance_mm - connector_start;  /* 计算并保存累计轮程。 */
        uint8_t raw = g_car.sensor.raw & 31u;  /* 计算并保存探头位图。 */
        uint8_t clusters = raw & ~(raw << 1);  /* 左移到对应位再参与计算，写入clusters。 */
        int16_t limit = CONNECTOR_CRUISE_SPEED;  /* 设置上限，取值为CONNECTOR_CRUISE_SPEED。 */
        if (cross_pattern || (clusters & (clusters - 1u)) || (raw & (raw >> 1) & (raw >> 2)))  /* 任一条件成立时。 */
            junction_slow_ticks = 12u;  /* 设置junction_slow_ticks，取值为12u。 */
        if (g_car.odom.distance_mm != connector_motion_mm) {  /* 距离毫米不等于连接段运动毫米时。 */
            connector_motion_mm = g_car.odom.distance_mm;  /* 设置连接段运动毫米，取值为距离毫米。 */
            connector_motion_tick = g_control_ticks;  /* 设置连接段运动时刻，取值为累计控制拍数。 */
        }
        if (travel >= CONNECTOR_FAST_MM)  /* 累计轮程达到或超过CONNECTOR_FAST_MM时。 */
            limit = CONNECTOR_FOLLOW_LIMIT;  /* 设置上限，取值为CONNECTOR_FOLLOW_LIMIT。 */
        else if (travel > CONNECTOR_FAST_MM / 2u)  /* 前面分支未命中，求出判断式，非零才执行分支。 */
            limit -= (int32_t)(limit - CONNECTOR_FOLLOW_LIMIT) * (travel - CONNECTOR_FAST_MM / 2u) / (CONNECTOR_FAST_MM / 2u);  /* 上限扣除右侧量。 */
        /* 进入分叉提前收至小圈速度，避免先压到150又恢复228。
         * 普通偏差不重复踩刹车，旧轮速过高时逐拍收回。 */
        if (junction_slow_ticks) {  /* junction_slow_ticks非零时。 */
            junction_slow_ticks--;  /* junction_slow_ticks减一。 */
            limit = SMALL_LOOP_SPEED;  /* 设置上限，取值为SMALL_LOOP_SPEED。 */
        }
        if (!stop && !missing && !obstacle_nearby && !rejoining &&
            (g_control_ticks - connector_motion_tick) * CONTROL_PERIOD_MS < 5000u) {  /* 所列条件同时成立时。 */
            if (output_left > limit) output_left = approach_command(previous_left, limit, OUTPUT_RAMP_ACCEL, 24);  /* 左轮输出指令超过上限时，按每拍升降幅度向目标靠近，写入左轮输出指令。 */
            if (output_right > limit) output_right = approach_command(previous_right, limit, OUTPUT_RAMP_ACCEL, 24);  /* 右轮输出指令超过上限时，按每拍升降幅度向目标靠近，写入右轮输出指令。 */
        } else {  /* 前面分支未命中。 */
            if ((g_control_ticks - connector_motion_tick) * CONTROL_PERIOD_MS >= 5000u) limit = UPPER_LOOP_LIMIT;  /* 检查经过的节拍是否满足时间限制，设置上限，取值为UPPER_LOOP_LIMIT。 */
            if (output_left > limit) output_left = limit;  /* 左轮输出指令超过上限时，设置左轮输出指令，取值为上限。 */
            if (output_right > limit) output_right = limit;  /* 右轮输出指令超过上限时，设置右轮输出指令，取值为上限。 */
        }
    } else junction_slow_ticks = 0;  /* 前面分支未命中，清零或复位junction_slow_ticks。 */
    if (!stop && state == RUN_FINISH) output_left = output_right = base;  /* 所列条件同时成立时，计算并保存左轮输出指令。 */
    /* 出岛时中央已接线，消除轮速斜坡遗留的左右差速。 */
    if (!stop && tangent_guard && !exit_branch && output_right > output_left) {
        /* 即使目标差速已经清零，两个轮速斜坡也可能继续左转；
         * 在实际发送处消除旧左差速，同时保留本拍平均前进量。 */
        output_left = output_right = (output_left + output_right) / 2;  /* 计算并保存左轮输出指令。 */
    } else if (!stop && route == UPPER_IN && (crossing || leaving_loop) &&
        physical_mask == 4u && mid_valid && abs_i16(mid_error) <= 50 && steer == 0) {  /* 前面分支未命中，所列条件同时成立时。 */
        int16_t mean = (output_left + output_right) / 2;  /* 计算并保存mean。 */
        output_left = (output_left + mean) / 2;  /* 计算并保存左轮输出指令。 */
        output_right = (output_right + mean) / 2;  /* 计算并保存右轮输出指令。 */
    }
publish_wheels:
    /* 路口识别只推进路线。下方两个十字由直道策略接管最终轮令，
     * 上方小圈和环岛沿用各自的弯道策略。避障、停车和故障优先。 */
    if (!stop && !fault && state == RUN_LINEFOLLOW) {  /* 所列条件同时成立时。 */
        uint8_t lower_pass = (route == START_X && front_sample_now == 31u) ||
            (route == LOWER_FIRST && crossing) ||
            (route == RETURN_X && hold_return && !corner) ||
            (route == FINISH_BLOCK && (!end_ready || wide_count));  /* 计算并保存lower_pass。 */
        if (lower_pass && !obstacle_nearby && !rejoining) {  /* 所列条件同时成立时。 */
            base = output_left = output_right = route >= RETURN_X ? SMALL_LOOP_SPEED :  /* 设置左右轮平均速度目标，取值为按条件选择两个候选值之一。 */
                (pass_speed > 0 ? pass_speed : TRACK_REFERENCE_SPEED);  /* 穿越速度无效时回退到参考速度。 */
            steer = 0;  /* 清零或复位左右轮半差速。 */
        } else if (route == FINISH_BLOCK && !end_ready) {  /* 前面分支未命中，所列条件同时成立时。 */
            base = output_left = output_right = BASE_SPEED_ALIGN;  /* 计算并保存左右轮平均速度目标。 */
            steer = 0;  /* 清零或复位左右轮半差速。 */
        }
    }
    /* Return straight: cap mean independently of steering, including
     * shortcuts through publish_wheels. Never accelerate a slow recovery. */
    if (!stop && !fault && state == RUN_LINEFOLLOW && route >= RETURN_X &&
        !loop_tail && !rejoining && !obstacle_nearby && !missing && !hold_output) {  /* 所列条件同时成立时。 */
        int16_t mean = (output_left + output_right) / 2;  /* 计算并保存mean。 */
        int16_t prev = (previous_left + previous_right) / 2;  /* 计算并保存上拍。 */
        int16_t diff = (output_right - output_left) / 2;  /* 计算并保存半轮差。 */
        int16_t old = (previous_right - previous_left) / 2;  /* 计算并保存原始。 */
        /* Give every clear front stripe steering authority, even if the
         * finish approach has bypassed the normal tracking calculation. */
        if (!crossing && !corner && single_line && physical_mask == front_sample_now &&
            physical_mask != 4u && !wide_count) {  /* 所列条件同时成立时。 */
            int16_t side = (physical_mask & 3u) ? 1 : -1;  /* 按条件选择两个候选值之一，写入侧向。 */
            int16_t minimum = (physical_mask & 17u) ? 110 : (physical_mask & 4u) ? 28 : 65;  /* 按条件选择两个候选值之一，写入minimum。 */
            if (side * diff < minimum) diff = side * minimum;  /* 求出判断式，非零才执行分支，计算并保存半轮差。 */
        }
        if (mean > SMALL_LOOP_SPEED) mean = SMALL_LOOP_SPEED;  /* mean超过SMALL_LOOP_SPEED时，设置mean，取值为SMALL_LOOP_SPEED。 */
        if (mean > prev + 4 && prev >= 0) mean = prev + 4;  /* 所列条件同时成立时，计算并保存mean。 */
        if (!corner && !crossing && !hold_return && single_line && physical_mask == front_sample_now) {  /* 所列条件同时成立时。 */
            diff = approach_command(old, diff, 8, 8);  /* 按每拍升降幅度向目标靠近，写入半轮差。 */
        }
        base = mean;  /* 设置左右轮平均速度目标，取值为mean。 */
        steer = diff;  /* 设置左右轮半差速，取值为半轮差。 */
        output_left = mean - diff;  /* 计算并保存左轮输出指令。 */
        output_right = mean + diff;  /* 计算并保存右轮输出指令。 */
    }
    /* 环内中央单线代表已经对准圆弧。即使编码器两帧之间没有有效运动量、
     * 已过后方分叉，也按几何半径保留差速。此分支不需要编码器来计算转角。
     * 已锁定的入环转向、切点预判、真正出岛、避障与停轮仍由各自逻辑接管。 */
    if (route == LOWER_OUT && physical_mask == 4u && !fork_preview &&
        !stop && !fault && state == RUN_LINEFOLLOW && !crossing && !leaving_loop &&
        !wide && !rejoining && !obstacle_nearby && !approach_object && !missing &&
        !hold_output && !corner && previous_left + previous_right > 0) {
        pace_bend(&g_car.pace, 4u, 1u, previous_left, previous_right, &output_left, &output_right);
    } else if (g_car.pace.valid_motion &&  /* 其他线形仍要求有效运动反馈，出口开放后要两次读数一致。 */
        !stop && !fault && !crossing && !leaving_loop && !loop_tail && !wide &&
        !rejoining && !missing && !hold_output && !filter_old_entry && !fork &&
        single_line && (physical_mask == front_sample_now ||
            (route == LOWER_OUT && !loop_exit_armed && !(front_sample_now & 17u) &&
             (front_sample_now & 10u) != 10u)) &&
        (route == START_X || route == UPPER_IN || route == RETURN_X ||
         (route == LOWER_FIRST && !(physical_mask & 17u)) ||
         (route == LOWER_OUT && !ring_noise_hold && (fork_phase == WAIT_REAR_FORK ||
          (fork_phase == WAIT_FRONT_FORK && g_car.odom.distance_mm - rear_fork_mm < SENSOR_ROW_GAP_MM)))) &&
        (!corner || !branch_lock)) {
        pace_bend(&g_car.pace, physical_mask, route == LOWER_OUT, previous_left, previous_right,
                  &output_left, &output_right);  /* 先调整转弯半径，再统一换算两侧速度。 */
    } else g_car.pace.edge_ticks = 0u;  /* 遇到其他线形时不沿用上个急弯的计时。 */
    /* 回线已居中时，保持刚才的前进量，允许继续纠偏。只补回被交接限速
     * 压掉的部分，不抬高正常巡航上限。侧探头见线、丢线、近障立即让出控制。 */
    if (rejoining && !stop && !fault && state == RUN_LINEFOLLOW &&
        !obstacle_nearby && !approach_object && !missing && !corner && !crossing &&
        physical_mask == 4u && front_sample_now == 4u &&
        output_left > 0 && output_right > 0) {
        int16_t mean = (previous_left + previous_right) / 2;
        int16_t lift = mean - (output_left + output_right) / 2;
        if (mean > BASE_SPEED_ALIGN && lift > 0) {
            output_left += lift;
            output_right += lift;
        }
    }
    /* 只有普通巡航允许提前用原始探头做一次小幅预纠偏。路口、避障、
     * 环岛、丢线判断继续使用三拍多数表决，单次噪声不能改变路线状态。 */
    if (!join_ticks && !stop && !fault && !corner && !crossing && !leaving_loop &&
        !rejoining && !hold_output && !filter_old_entry && !fork && !fork_preview &&
        !obstacle_nearby && !approach_object && !missing && !exit_guard &&
        !junction_slow_ticks && !loop_tail && !small_loop && state == RUN_LINEFOLLOW &&
        (route == START_X || route == UPPER_IN || route == RETURN_X) &&
        g_car.pace.valid_motion && output_left > 0 && output_right > 0 &&
        (physical_mask == 4u || (front_sample_now == 4u && g_car.pace.trim_ticks &&
         g_car.pace.trim_ticks <= 8u && (physical_mask == 2u || physical_mask == 8u)))) {
        int16_t mean = (output_left + output_right) / 2;
        int16_t previous = (g_car.pace.left + g_car.pace.right) / 2;
        if (front_sample_now == 4u && physical_mask != 4u) {
            /* 回中首拍就收差速，不能在多数投票尚未更新时继续加转向。 */
            output_left = output_right = previous;
        } else if (front_sample_now == 4u && mean >= TRACK_REFERENCE_SPEED - 5 &&
            route != RETURN_X && (!mid_valid || abs_i16(mid_error) <= 50)) {
            int16_t next = previous + (int)PACE_CRUISE_STEP;
            int16_t rise = (next > ROAD_CRUISE_COMMAND ? ROAD_CRUISE_COMMAND : next) - mean;
            if (rise > 0) { output_left += rise; output_right += rise; }
        } else if (front_sample_now == 2u || front_sample_now == 6u ||
                   front_sample_now == 8u || front_sample_now == 12u) {
            int16_t preview = (front_sample_now & 2u) ? 6 : -6;
            if (mean > 100 && abs_i16(output_right - output_left) <= 12) {
                if (previous >= TRACK_REFERENCE_SPEED && previous <= ROAD_CRUISE_COMMAND)
                    mean = previous;
                output_left = mean - preview;
                output_right = mean + preview;
            }
        }
    }
    if (join_ticks) {
        int16_t prev = (g_car.pace.left + g_car.pace.right) / 2;
        int16_t trim = (g_car.pace.right - g_car.pace.left) / 2;
        uint32_t travel = g_car.odom.distance_mm - join_start;
        /* 只跨过约一排探头的距离。外侧、连续偏航或路口立即按正常循迹处理。 */
        if (stop || fault || corner || crossing || leaving_loop || approach_object ||
            obstacle_nearby || state != RUN_LINEFOLLOW || (physical_mask & 17u) ||
            (physical_mask & 10u) == 10u || prev <= 0 || travel >= SENSOR_ROW_GAP_MM ||
            (missing && g_control_ticks - missing_since >= 200u / CONTROL_PERIOD_MS)) {
            join_ticks = 0;
        } else {
            int16_t mean = prev;
            int16_t tail;
            if (physical_mask && !missing) {
                /* 短暂压到相邻探头不切换速度档，持续偏离时才收速。 */
                int16_t goal = (physical_mask & 4u) || g_car.pace.trim_ticks < 8u ?
                    TRACK_REFERENCE_SPEED : 255;
                mean = approach_command(prev, goal, 4, 4);
            }
            /* 车头刚回到线时先保持航向修正，随行程按二次曲线平滑撤掉。 */
            tail = (int32_t)join_trim * mean * (int32_t)(SENSOR_ROW_GAP_MM - travel * travel / SENSOR_ROW_GAP_MM) /
                   (int32_t)(1000u * SENSOR_ROW_GAP_MM);
            if (physical_mask & 3u) tail += (physical_mask & 4u) ? 12 : 40;
            /* 交接以后也不延迟右二的响应。 */
            if (front_sample_now == 8u || physical_mask == 8u) tail -= 48;
            else if (physical_mask & 8u) tail -= 12;
            trim = approach_command(trim, tail, 5, 5);
            output_left = mean - trim;
            output_right = mean + trim;
            --join_ticks;
        }
    }
    previous_stop = stop;  /* 设置上次停车，取值为停轮请求。 */
    /* 路线状态只选方向。除入环分叉和接近障碍外，所有路段共用相同的配速，
     * 即使直线、转弯、路口在几拍内来回切换，也不再各自加载增速倍率。 */
    if (!stop && !fault && state == RUN_LINEFOLLOW) {
        pace_mode = PACE_FOLLOW;
        if (!obstacle_nearby && !rejoining && !approach_object && route != FINISH_BLOCK) {
            uint8_t launch = route == START_X || route == LOWER_FIRST;  /* 起点至首处分叉，含下十字两侧。 */
            if (!sampled_mask || missing || hold_output || (launch && !front_sample_now)) {
                pace_mode = PACE_GAP;
                g_car.pace.launch_gap = launch;  /* 即便这一拍刚算出G，发车直道漏线期间也不提速。 */
            }
            if (!corner && !fork && !crossing && !wide && !exit_guard && !leaving_loop &&
                !filter_old_entry) {
                uint8_t seen = sampled_mask | front_sample_now;  /* 原始或滤波任一看见外沿、分叉，都停止放宽标定。 */
                if (pace_mode != PACE_GAP && physical_mask == 4u && front_sample_now == 4u &&
                    (!mid_valid || abs_i16(mid_error) <= 50) &&
                    (launch || (route == UPPER_IN && connector_line_seen && !junction_slow_ticks)))
                    pace_mode = PACE_STRAIGHT;  /* 长直道仍用两排居中的严格条件更新已有标定。 */

                /* 窄线常在中央和左二、右二之间跳动。仅在首次标定时容忍短时修正。
                 * 全白只允许延续已有采样窗口。寻线、限速和分叉判断照常执行。 */
                if (launch && !g_car.pace.gain_milli && !fork_preview &&
                    !(seen & 17u) && (seen & 10u) != 10u &&
                    front_center_age <= 80u / CONTROL_PERIOD_MS &&
                    (pace_mode != PACE_GAP ||
                     (g_car.pace.learning && front_center_age <= 40u / CONTROL_PERIOD_MS)))
                    g_car.pace.launch_line = 1u;  /* 还须通过实际轮令和双轮脉冲检查。 */
            }
        }

        /* 各路段分别选择转向目标，最后再按上拍真正给出的轮令平滑转向。
         * 十字强制直穿、切点离环、终点定位、丢线回扫及避障交接都不继承旧转向。 */
        if (route != FINISH_BLOCK && !tangent_guard && !crossing && !leaving_loop &&
            !hold_return && !wide && !exit_seek_ticks && !rejoining && !obstacle_nearby &&
            !fork_preview && !(route == START_X && front_sample_now == 31u)) {
            /* 17 = 0b10001，表示任一最外探头。比较的是整轮差，160 对应半差速 80。
             * 急弯回中优先收掉原来的大差速，避免继续压向另一侧。 */
            if ((sampled_mask & 17u) || (corner && !single_line) ||
                (abs_i16(g_car.pace.right - g_car.pace.left) > 160 &&
                 abs_i16(output_right - output_left) < 160))
                g_car.pace.steer_step = road_curve ? 18u : STEER_EDGE_STEP;
            else if (corner || route == LOWER_OUT || route == UPPER_OUT || loop_tail ||
                     abs_i16(output_right - output_left) > 80)  /* 半差速超过 40 按持续弯处理。 */
                g_car.pace.steer_step = road_curve ? 13u : STEER_ARC_STEP;
            else
                g_car.pace.steer_step = STEER_TRIM_STEP;
        }

        /* 第一处分叉前慢慢收速。前排不能清楚区分两个入口时，不靠加速闯过去。 */
        /* 斜着靠近十字时，会依次经历半排见黑、全黑。即使路线已确定
         * 需要直穿，也逐拍撤掉已有差速，避免内轮从反转直接跳回推进。
         * 起步就全黑、避障、主动停车的命令不经过这段过渡。 */
        if (g_car.pace.valid_motion && !rejoining && !obstacle_nearby && !approach_object &&
            ((route == START_X && front_sample_now == 31u) ||
             (route == LOWER_FIRST && (crossing || fork_preview))))
            g_car.pace.steer_step = STEER_EDGE_STEP;
        if (route == LOWER_CLEAR || route == LOWER_IN ||
            (route == LOWER_OUT && g_control_ticks - lower_entry_tick < LOWER_COMMIT_TICKS))
        {
            /* 第一个分叉后限制重新加速的峰值。交给 pace 同比缩放两轮，
             * 不改两轮差速比例。已受实际车速限制的快车保持原有轨迹。 */
            uint32_t entry = PACE_ENTRY_MM_S;
            if ((route == LOWER_CLEAR || route == LOWER_IN) && g_car.pace.gain_milli) {
                uint32_t cruise = (210u * g_car.pace.gain_milli + 999u) / 1000u;
                if (entry > cruise) entry = cruise;
            }
            g_car.pace.road_limit = (uint16_t)entry;
        }
        else if (route == LOWER_FIRST && !crossing)
            g_car.pace.road_limit = PACE_FORK_MM_S -
                (PACE_FORK_MM_S - PACE_ENTRY_MM_S) * fork_preview / 3u;

        if (approach_object && !rejoining && (route == START_X || route == UPPER_IN)) {
            g_car.pace.approach_cm = approach_cm;
            if (g_car.pace.gain_milli) {
                uint16_t limit = approach_speed_limit(approach_cm);
                if (g_car.avoid.ahead && g_car.avoid.centered && !physical_mask) {
                    /* 确认断线的五拍内先收速，仍由避障模块判断是否接管。 */
                    uint16_t pending = PACE_ROAD_MM_S - (PACE_ROAD_MM_S - PACE_APPROACH_MM_S) *
                                       g_car.avoid.centered / AVOID_GAP_CONFIRM_TICKS;
                    if (pending < limit) limit = pending;
                }
                g_car.pace.road_limit = limit;
            }
        }
    }
    pace_drive(&g_car.pace, g_control_ticks, pace_mode, output_left, output_right);
    /* 真正出口的原始、滤波分叉依次出现时，先收回1/3、2/3左转量。
     * 两轮合计不变。确认出口后改用出口的两排纠偏，避免残余差速产生突跳。 */
    if (route == LOWER_OUT && fork_preview && !obstacle_nearby && !approach_object &&
        !rejoining && !stop && !fault && g_car.pace.left > 0 && g_car.pace.right > g_car.pace.left) {
        int16_t release = (g_car.pace.right - g_car.pace.left) * fork_preview / 6;
        g_car.pace.left += release;   /* 内侧少刹一点。 */
        g_car.pace.right -= release;  /* 外侧同步收油，车身平均指令不变。 */
    }
    send_wheel_command(g_car.pace.left, g_car.pace.right);  /* 串口输出换算后的速度。 */
    if (ring_event && !fault && state != RUN_FINISH) oled_show_ring(ring_event);  /* 所列条件同时成立时，提交当前路线阶段。 */
    /* L/R报告实际限幅和平滑后的命令，而非限幅前的理论值。 */
    /* 回放保留五个探头的真实滤波结果，便于看到被忽略的右侧直线。 */
    send_telemetry_if_due(g_car.sensor.error, (g_car.pace.right-g_car.pace.left)/2,
                          (g_car.pace.left+g_car.pace.right)/2, g_car.pace.left, g_car.pace.right,
                          sampled_mask, route, fault || state == RUN_FINISH);  /* 按周期记录轨迹并发送遥测。 */
    if (fault) {  /* 锁存故障号非零时。 */
        /* 故障提示不被常规E/L/R刷新覆盖；只写一次，避免阻塞控制。 */
        if (shown_fault != fault) {  /* 已显示的故障不等于锁存故障号时。 */
            static const char * const stalled[] = {"STALL A", "STALL B", "STALL C", "STALL D"};  /* 计算并保存stalled[]。 */
            oled_show_status("STOP", fault >= 5 ? stalled[fault - 5] : fault == 1 ? "LOST LINE" :
                             fault == 2 ? "TURN TIMEOUT" : "WIDE LINE");  /* 提交两行状态文字。 */
            shown_fault = fault;  /* 设置已显示的故障，取值为锁存故障号。 */
        }
    } else if (state == RUN_FINISH) {  /* 前面分支未命中，运行阶段等于已停车到达时。 */
        if (shown_fault != 3u) {  /* 已显示的故障不等于3u时。 */
            oled_show_status("STOP", "END");  /* 提交两行状态文字。 */
            shown_fault = 3u;  /* 设置已显示的故障，取值为3u。 */
        }
    } else if (route == FINISH_BLOCK) {  /* 前面分支未命中，当前赛道路段等于终点路段时。 */
        if (!final_display) { oled_show_status("crossing 2","END RUN"); final_display=1; }  /* final_display为零时，提交两行状态文字。 */
        else if (end_ready && final_display==1) { oled_show_ring("END WAIT  "); final_display=2; }  /* 前面分支未命中，所列条件同时成立时，提交当前路线阶段。 */
    } else if (g_car.avoid.state == AVOID_PARALLEL || g_car.avoid.state == AVOID_BYPASS) {  /* 前面分支未命中，任一条件成立时。 */
        /* 绕障扫掠诊断：显示当前角度距离和阶段。 */
        static uint32_t side_oled_tick;  /* 跨调用保留side_oled_tick。 */
        if (g_control_ticks - side_oled_tick >= 100u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            side_oled_tick = g_control_ticks;  /* 设置side_oled_tick，取值为累计控制拍数。 */
            oled_show_side(g_car.avoid.side_cm, (uint8_t)g_car.avoid.state,
                           servo_get_angle());  /* 更新显示 oled_show_side。 */
        }
    } else if (ultrasonic_get_distance_cm() > 0u && ultrasonic_get_distance_cm() <= 20u) {  /* 前面分支未命中，所列条件同时成立时。 */
        /* 接近障碍时显示 CM/避障阶段/前排误差，方便实车判断有没有测到。 */
        static uint32_t cm_oled_tick;  /* 跨调用保留cm_oled_tick。 */
        if (g_control_ticks - cm_oled_tick >= 100u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            cm_oled_tick = g_control_ticks;  /* 设置cm_oled_tick，取值为累计控制拍数。 */
            oled_show_distance(ultrasonic_get_distance_cm(),
                               (uint8_t)g_car.avoid.state, g_car.sensor.error,
                               physical_mask,
                               (uint8_t)((corner ? 1u : 0u) | (crossing ? 2u : 0u) |
                                         (wide ? 4u : 0u) | (exit_guard ? 8u : 0u)),
                               (uint8_t)centered_ticks, g_car.sensor.raw,
                               servo_at_front(), servo_get_angle());  /* 更新显示 oled_show_distance。 */
        }
    } else {  /* 前面分支未命中。 */
        update_oled_if_due(g_car.sensor.error, g_car.pace.left, g_car.pace.right);  /* 实时观察两侧的最终轮令。 */
    }
}
/* 上电后进入这里。
 * 初始化只做一次；
 * while 循环不断收串口。
 * 主循环看见节拍改变才做一次控制，因此循环转了多少圈不等于过去多少毫秒。 */
int main(void)  /* 接口用途：运行固件主循环。 */
{
    uint32_t last_tick = 0, encoder_request_tick = 0;  /* 计算并保存上次时刻。 */
    uint8_t last_display_ms = 0, query_pending = 0;  /* 计算并保存last_display_ms。 */

    /* 模块初始化 */
    car_init();  /* 完成整车外设和控制状态初始化。 */

    while (1) {  /* 条件为真就重复，条件失效后退出循环。 */
        /* 解析 AT8236 返回帧，更新四个编码器计数。 */
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
        /* 处理来自蓝牙或 USB-TTL 的 PID 调参命令。 */
        bluetooth_poll();  /* 处理上位机命令与扫描结果。 */
        {
            uint8_t request = bluetooth_take_dump_request();  /* 计算并保存request。 */
            if (request) start_dump(request == 2u);  /* request非零时，启动历史数据导出。 */
        }
        if (trace_frozen) {  /* trace_frozen非零时。 */
            replay_step();  /* 推进记录回放。 */
            continue; /* 回放结束保持停车，再发DUMP重播，复位开始新一轮。 */
        }
#endif  /* 结束条件编译范围。 */

        /* 每出现新的 10 ms 节拍，执行一次循迹控制。 */
        /* 节拍计数就是中断写入的通知标志。只读一次，处理期间到达的
         * 新节拍留给下次主循环；不会对同一份传感器读数重复投票。 */
        uint32_t pending_tick = g_control_ticks;  /* 设置待处理时刻，取值为累计控制拍数。 */
        if (pending_tick != last_tick) {  /* 待处理时刻不等于上次时刻时。 */
            /* TIM2是测距用的1MHz自由运行计数器，只读，不清零。 */
            uint16_t begin = TIM_GetCounter(ULTRASONIC_TIM);  /* 取得当前计时器读数，写入begin。 */
            uint16_t elapsed_us;  /* 声明已用时间微秒。 */
            g_car.missed_ticks += pending_tick - last_tick - 1u;  /* g_car.missed_ticks累加右侧增量。 */
            last_tick = pending_tick;  /* 设置上次时刻，取值为待处理时刻。 */
            last_display_ms = 0;  /* 清零或复位last_display_ms。 */
            control_step();  /* 执行一次10毫秒控制，采样后决定轮速。 */
            elapsed_us = (uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - begin);  /* 计算并保存已用时间微秒。 */
            if (elapsed_us > g_car.max_control_us) g_car.max_control_us = elapsed_us;  /* 已用时间微秒超过最大控制微秒时，设置最大控制微秒，取值为已用时间微秒。 */

            query_pending = encoder_query_due(last_tick, encoder_request_tick);  /* 判定是否到达下一次编码器查询时刻，写入query_pending。 */
        } else if (query_pending && control_ms <= CONTROL_PERIOD_MS - 4u &&
                   /* 轮令约占3 ms。避障连续换速时若不得不同拍查询，先留出串口帧间隔。 */
                   (!avoid_can_wait_encoder(g_car.avoid.state) || avoid_command_tick != last_tick || control_ms >= 5u) &&
                   at8236_tx_ready()) {  /* 前面分支未命中，所列条件同时成立时。 */
            /* 先发轮速，约 3 ms 后 DMA 空闲时再发查询。预留完整的发送时间，
             * 防止另一条长报文跨到下一拍，阻塞电机更新。 */
            query_pending = 0;  /* 清零或复位query_pending。 */
            encoder_request_tick = last_tick;  /* 设置encoder_request_tick，取值为上次时刻。 */
            at8236_read_encoder();  /* 向驱动板请求四轮累计计数。 */
        } else {  /* 前面分支未命中。 */
            /* 每毫秒最多写一个小块，最后两毫秒留给下一次采样。 */
            uint8_t ms = control_ms;  /* 设置毫秒，取值为本拍内的毫秒位置。 */
            if (ms != last_display_ms && ms > 0 && ms < CONTROL_PERIOD_MS - 2u) {  /* 所列条件同时成立时。 */
                last_display_ms = ms;  /* 设置last_display_ms，取值为毫秒。 */
                oled_service();  /* 在控制间隙刷新最多两个字符。 */
            }
        }
    }
}
