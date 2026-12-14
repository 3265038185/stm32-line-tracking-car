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
#include "main.h"

car_state_t g_car;

/* SysTick 计数（10ms 一次），主循环据此调度 control_step */
/* volatile 告诉编译器每次都去读这个变量。
 * SysTick 中断负责写，主循环负责读；
 * 数值增加 1 表示又过了一个控制周期。 */
static volatile uint32_t g_control_ticks;
static volatile uint8_t control_ms; /* 本拍内的毫秒位置，0..9 */

void afio_remap_config(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);   /* 释放 PB4 */
    GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);              /* OLED PB8/PB9 */
}

void gpio_led_init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_StructInit(&g);
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Pin   = LED_PIN;
    GPIO_Init(LED_PORT, &g);
    GPIO_SetBits(LED_PORT, LED_PIN);      /* 默认熄灭 */
}

void signal_led_on(void)  { GPIO_ResetBits(LED_PORT, LED_PIN); }   /* 低电平点亮 */
static void signal_led_off(void) { GPIO_SetBits(LED_PORT, LED_PIN); }

void systick_init(void)
{
    /* 72 MHz × 0.001 s = 72000 个核心时钟；CMSIS 内部写 LOAD=71999，同时使能计数和异常请求。 */
    if (SysTick_Config(SYSCLK_HZ / 1000u)) {
        while (1);
    }
}

void nvic_config(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
}

/* 交点很窄，可能在两次控制之间完整经过。中断只记录证据，
 * 主循环负责路线切换。事件序号只由中断写，避免读后清零丢事件。 */
static volatile uint32_t x_events;
enum { X_OFF, X_ENTRY, X_EXIT };
static volatile uint8_t x_enabled, exit_scan;
void SysTick_Handler(void)
{
    static uint8_t sides, left_ms, right_ms, center_gap;
    static uint16_t age, scan_age;
    static uint8_t previous_mode;
    uint8_t mode = x_enabled;
    if (mode != previous_mode) {
        previous_mode = mode;
        exit_scan = 0;
        scan_age = 0;
        sides = left_ms = right_ms = center_gap = 0;
        age = 0;
    }
    if (mode != X_OFF) {
        uint16_t pins = GPIO_ReadInputData(SENSOR_PORT);
        uint16_t left = SENSOR1_PIN | SENSOR2_PIN;
        uint16_t right = SENSOR4_PIN | SENSOR5_PIN;
        if (!SENSOR_BLACK_LEVEL) pins = (uint16_t)~pins;
        /* 出口只看前排。中央保持见黑时，分次记住左一、左二、右二、右一。
         * 同一次采样允许跨过相邻探头，窄交点不要求两路同时见黑。 */
        if (mode == X_EXIT) {
            if (!(pins & SENSOR3_PIN) || (exit_scan && ++scan_age > 500u))
                exit_scan = 0;
            if (pins & SENSOR3_PIN) {
                if (!exit_scan && (pins & SENSOR1_PIN)) {
                    exit_scan = 1;
                    scan_age = 0;
                }
                if (exit_scan == 1 && (pins & SENSOR2_PIN)) exit_scan = 2;
                if (exit_scan == 2 && (pins & SENSOR4_PIN)) exit_scan = 3;
                if (exit_scan == 3 && (pins & SENSOR5_PIN)) {
                    x_events++;
                    exit_scan = 0;
                }
            }
        } else {
            if (sides && ++age > 500u) sides = 0;
            if (!(pins & SENSOR3_PIN)) {
                left_ms = right_ms = 0;
                if (center_gap < 4u) center_gap++;
                if (center_gap >= 4u) sides = 0;
            } else {
                center_gap = 0;
                /* 每侧持续两毫秒才计入。两侧可以同时出现，也可任意先后。 */
                if ((pins & left) != left) left_ms = 0;
                else if (left_ms < 2u) left_ms++;
                if ((pins & right) != right) right_ms = 0;
                else if (right_ms < 2u) right_ms++;
                if (left_ms == 2u) { sides |= 1u; age = 0; }
                if (right_ms == 2u) { sides |= 2u; age = 0; }
                if (sides == 3u) {
                    x_events++;
                    sides = left_ms = right_ms = 0;
                }
            }
        }
    }
    if (++control_ms >= CONTROL_PERIOD_MS) {
        control_ms = 0;
        g_control_ticks++;
    }
}

/*
 * 函数：abs_i16
 * 作用：返回 16 位控制误差的绝对值，用于判断是否进入弯道。
 */
static int16_t abs_i16(int16_t v)
{
    return (v < 0) ? (int16_t)-v : v;
}


/*
 * 函数：send_telemetry_if_due
 * 作用：按 20 ms 周期发送循迹数据，供 VOFA+ 绘图和 MATLAB 保存。
 * 通道：error、steer、base、left_cmd、right_cmd。
 */
#if USE_BLUETOOTH
/* 800点环形缓存，只在主循环读写，写满后覆盖最早的数据。 */
#define TRACE_ROWS 800u
typedef struct {
    uint32_t tick;
    int16_t error, left, right;
    uint8_t mask;
    uint8_t middle_route; /* 高4位路线阶段，低4位中排位图；利用原结构体填充位 */
} trace_row_t;
static trace_row_t trace_rows[TRACE_ROWS];
static uint16_t trace_write, trace_count, replay_index, replay_left;
static uint32_t replay_tick, first_tick;
static uint8_t trace_frozen, trace_terminal, replay_detail;

/* 停车后回放最近的轨迹。
 * detail 为非零时多输出中排和赛道阶段。
 * 数组写满会从头覆盖，所以最早一行可能在数组中间。 */
static void start_dump(uint8_t detail)
{
    at8236_set_speed_all(0, 0);
    trace_frozen = 1;
    replay_detail = detail;
    replay_index = (trace_count == TRACE_ROWS) ? trace_write : 0;
    replay_left = trace_count;
    first_tick = trace_rows[replay_index].tick;
    replay_tick = g_control_ticks;
}

/* 每隔至少两拍发一行。
 * % TRACE_ROWS 表示取余数，读完数组末尾就回到下标 0。
 * replay_left 减到零表示已经发完。 */
static void replay_step(void)
{
    trace_row_t *row;
    if (!replay_left || g_control_ticks - replay_tick < 2u) return;
    replay_tick = g_control_ticks;
    row = &trace_rows[replay_index];
    if (replay_detail) {
        bluetooth_send_num((row->tick - first_tick) * CONTROL_PERIOD_MS);
        bluetooth_send_str(",");
        bluetooth_send_num(row->mask);
        bluetooth_send_str(",");
        bluetooth_send_firewater(row->middle_route & 15u, row->middle_route >> 4,
                                 row->error, row->left, row->right);
    } else bluetooth_send_firewater((row->tick - first_tick) * CONTROL_PERIOD_MS,
                                    row->mask, row->error, row->left, row->right);
    replay_index = (replay_index + 1u) % TRACE_ROWS;
    replay_left--;
}
#endif

/* 实时五列依次为偏差、转向量、前进量、左轮令、右轮令。
 * 轮令是发给板子的目标值。
 * physical_mask 保留前排实际看到的位图；
 * route 和中排共存一个字节，方便停车后解释当时为什么转弯。 */
static void send_telemetry_if_due(int32_t error, int32_t steer,
                                  int32_t base, int32_t left_cmd,
                                  int32_t right_cmd, uint8_t physical_mask,
                                  uint8_t route, uint8_t terminal)
{
#if USE_BLUETOOTH
    static uint8_t divider = 0;

    if (++divider < 2u && !(terminal && !trace_terminal)) return;
    divider = 0;
    if (!bluetooth_monitor_sonar(g_control_ticks))
        bluetooth_send_firewater(error, steer, base, left_cmd, right_cmd);
    if (trace_terminal) return;
    trace_rows[trace_write].tick = g_control_ticks;
    trace_rows[trace_write].mask = physical_mask;
    trace_rows[trace_write].middle_route = (route << 4) | mid_mask;
    trace_terminal = terminal;
    trace_rows[trace_write].error = (int16_t)error;
    trace_rows[trace_write].left = (int16_t)left_cmd;
    trace_rows[trace_write].right = (int16_t)right_cmd;
    trace_write = (trace_write + 1u) % TRACE_ROWS;
    if (trace_count < TRACE_ROWS) trace_count++;
#else
    (void)error;
    (void)steer;
    (void)base;
    (void)left_cmd;
    (void)right_cmd;
    (void)physical_mask;
    (void)route;
    (void)terminal;
#endif
}

/*
 * 函数：update_oled_if_due
 * 作用：周期性刷新 OLED，避免每个 10 ms 控制周期都进行大量 I2C 传输。
 * 显示内容：E=循迹误差，L=左侧目标速度，R=右侧目标速度。
 */
static void update_oled_if_due(int16_t error, int16_t left_cmd,
                               int16_t right_cmd)
{
    static uint8_t divider = 0;

    if (++divider < 50u) return;          /* 10 ms × 50 = 500 ms */
    divider = 0;

    oled_show_tuning(error, left_cmd, right_cmd);
}

/*
 * 函数：car_init
 * 作用：初始化小车运行所需的全部模块。
 * 顺序：底层外设 → 传感器 → 控制器 → 定时节拍。
 */
static void car_init(void)
{
    afio_remap_config();
    gpio_led_init();
    nvic_config();

    at8236_init();                         /* 四个电机和四个编码器 */
#if USE_BLUETOOTH
    bluetooth_init();                      /* HC-05 或 USB-TTL */
#endif
    sensor_init();                         /* 五路循迹传感器 */
    oled_init();                           /* OLED 没接也不会阻塞 */
    oled_show_tuning(0, 0, 0);              /* 显示初始状态 */
    ultrasonic_init();                     /* 超声波避障 */
    servo_init();                          /* HC-SR04 云台舵机 */
#if SERVO_SCAN_ON_START
    servo_scan_request();                  /* 上电先扫一遍（范围见 SERVO_SCAN_*），扫描期间不自动起步 */
#endif

    pid_init(&g_car.pid);                  /* 加载 PID 默认参数 */
    odom_reset(&g_car.odom);               /* 清零里程 */
    track_init(&g_car.track);              /* 初始化循迹状态机 */
    avoid_init(&g_car.avoid);              /* 初始化避障状态机 */

    systick_init();                        /* 建立 10 ms 控制节拍 */
    signal_led_off();
    at8236_set_speed_all(0, 0);                  /* 上电先停止所有电机 */
}

/* 连贯循迹：有线走弧线，短丢线保留方向，持续丢线才原地找线。
 * 超时停车锁存，复位解除。所有计时使用SysTick，避免OLED耗时拉长保护时间。 */
/* 两排都使用前排探头间距的百分数作坐标，车体左负右正。 */
/* 两个前轮的路程绝对值之和。只在两轮都受命前进时近似车身沿线距离；
 * 用无符号差处理累计编码器跨过32位边界。 */
#define PAIR_COUNTS(mm) ((2u * ENCODER_COUNTS_PER_WHEEL_REV * (mm)) / WHEEL_CIRCUMFERENCE_MM_Q)
#define PATH_SAMPLES (SENSOR_ROW_GAP_MM / 4u + 5u)
typedef struct {
    uint32_t travel;
    int16_t error;
    uint8_t mask;
    uint8_t before_turn; /* 此点采在上一次调头前，中排必须亲自确认黑线 */
} front_record_t;

typedef enum { PATH_RESET, PATH_FORWARD, PATH_TURN } path_motion_t;

static uint32_t encoder_step(uint32_t now, uint32_t previous)
{
    uint32_t delta = now - previous;
    return delta > 0x7fffffffu ? 0u - delta : delta;
}

/* 每轮单独看累计脉冲。同侧一只轮转动不能掩盖另一只卡住。
 * 已发出的指令与下一目标同向且均达到起转区，才开始计时。 */
/* ch是板端轮通道；sent是上一拍真实命令，goal指向本拍待发送目标。只有真实命令足以驱动车轮且收到新的编码器帧，才有依据判断受阻。调用者根据返回值决定是否停车。 */
static uint8_t check_turn_wheel(unsigned ch, int16_t sent, int16_t *goal,
                                int16_t limit, uint32_t now, uint32_t frame)
{
    static struct {
        uint32_t frame, sampled, moved, count;
        int8_t direction;
        uint8_t assist;
    } wheel[4];
    int8_t sign = *goal < 0 ? -1 : 1;
    uint32_t count = (uint32_t)at8236_encoder_total(ch);
    if (sign * sent < ARC_INNER_MIN || sign * *goal < ARC_INNER_MIN ||
        wheel[ch].direction != sign || now - wheel[ch].sampled > 160u / CONTROL_PERIOD_MS) {
        wheel[ch].direction = sign * sent >= ARC_INNER_MIN && sign * *goal >= ARC_INNER_MIN ? sign : 0;
        wheel[ch].count = count;
        wheel[ch].sampled = wheel[ch].moved = now;
        wheel[ch].frame = frame;
        wheel[ch].assist = 0;
    } else if (wheel[ch].frame != frame) {
        wheel[ch].frame = frame;
        wheel[ch].sampled = now;
        /* 以累计约半毫米为进展；单个噪声脉冲不会反复重置计时。 */
        if (encoder_step(count, wheel[ch].count) >= 7u) {
            wheel[ch].count = count;
            wheel[ch].moved = now;
        }
        if (now - wheel[ch].moved >= TURN_STALL_STOP_MS / CONTROL_PERIOD_MS) return 1;
        wheel[ch].assist = now - wheel[ch].moved >= TURN_ASSIST_WAIT_MS / CONTROL_PERIOD_MS;
    }
    if (wheel[ch].assist && sign * *goal < limit) {
        int16_t boosted = sign * *goal + TURN_ASSIST_STEP;
        *goal = sign * (boosted > limit ? limit : boosted);
    }
    return 0;
}

/* 用前轮编码器估算前进路程，找出车身中排此刻经过的位置，当初被前排看到时的记录。
 * 返回指向记录的指针；
 * 返回 0 表示本拍没有可信的历史。 */
/* 返回值指向已有的前排历史记录，也可能为空。要匹配的是车身走过两排间距之前看到的线，因此停车和原地转向不能按普通前进更新位置历史。 */
static const front_record_t *front_at_middle(const sensor_t *front, path_motion_t motion)
{
    static front_record_t path[PATH_SAMPLES];
    static unsigned count, next;
    static uint32_t travel, last_sample, last_frame, last_tick, prev_l, prev_r;
    static uint8_t paused;
    static uint32_t pause_tick;
    uint32_t frame = at8236_encoder_frame();
    uint8_t fresh = frame != last_frame;
    uint32_t dl = 0, dr = 0;
    unsigned i;
    const front_record_t *best = 0;
    uint32_t nearest = PAIR_COUNTS(12u) + 1u;
    if (motion == PATH_RESET || g_control_ticks - last_tick > 300u / CONTROL_PERIOD_MS ||
        (paused && g_control_ticks - pause_tick >= TURN_TIMEOUT_TICKS)) {
        count = next = paused = 0;
        if (motion == PATH_RESET) { last_frame = frame; return 0; }
    }
    if (fresh) {
        uint32_t l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);
        uint32_t r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);
        dl = encoder_step(l, prev_l);
        dr = encoder_step(r, prev_r);
        prev_l = l;
        prev_r = r;
        last_frame = frame;
        last_tick = g_control_ticks;
        if (dl > PAIR_COUNTS(40u) || dr > PAIR_COUNTS(40u)) count = next = paused = 0;
    }
    if (motion == PATH_TURN) {
        /* 原地旋转也有大量编码器脉冲。保留入弯记录，但冻结前进里程。 */
        if (count && !paused) {
            for (i = 0; i < count; i++) path[i].before_turn = 1;
            paused = 1;
            pause_tick = g_control_ticks;
        }
        return 0;
    }
    /* 横跨“旋转→前进”的首帧只用作新起点，不能算入直行距离。 */
    if (paused && !fresh) return 0;
    if (fresh) {
        if (!count) travel = 0;
        else if (!paused) travel += dl + dr;
        paused = 0;
        if (!count || travel - last_sample >= PAIR_COUNTS(4u)) {
            path[next].travel = last_sample = travel;
            path[next].error = front->error;
            path[next].mask = front->raw;
            path[next].before_turn = 0;
            next = (next + 1u) % PATH_SAMPLES;
            if (count < PATH_SAMPLES) count++;
        }
    }
    /* 启动后先走满排距；找最接近当前中排位置的记录，拒绝大间隙。 */
    if (!count || travel - path[(next + PATH_SAMPLES - count) % PATH_SAMPLES].travel <
                  PAIR_COUNTS(SENSOR_ROW_GAP_MM)) return 0;
    for (i = 0; i < count; i++) {
        uint32_t distance = encoder_step(travel - path[i].travel, PAIR_COUNTS(SENSOR_ROW_GAP_MM));
        if (distance < nearest) { nearest = distance; best = &path[i]; }
    }
    if (best) {
        uint8_t mask = best->mask;
        uint8_t groups = mask & ~(mask << 1);
        if (!groups || (groups & (groups-1u)) || mask == 15u || mask == 30u || mask == 31u)
            return 0;
        /* 转向时轮胎可能滑动，两排探头也横向交错半格。
         * 转向前的每一条记录只在中排实测与它相距不超过半格时才可采用。 */
        if (best->before_turn && (!mid_valid ||
            abs_i16(mid_error - best->error) > SENSOR_ERROR_SCALE / 2)) return 0;
    }
    return best;
}

/* front 是本拍选中的前线，past 是按路程找到的历史。
 * 函数同时给两个结果：返回值是横向位置，写入 *usable 的标志说明能否采用。
 * 只有 usable 为真时，位置 0 才可解释为居中。 */
static int16_t estimate_middle(const sensor_t *front, const front_record_t *past, uint8_t *usable)
{
    static uint8_t anchored;
    static int16_t middle_anchor;
    static uint32_t anchor_tick;
    uint32_t age = g_control_ticks - anchor_tick;
    int16_t estimate;
    uint8_t bits = front->raw;
    /* 去掉低位零后，连续的一组1满足 bits & (bits+1) == 0。 */
    while (bits && !(bits & 1u)) bits >>= 1;
    if (!bits || front->active >= 4u || (bits & (bits + 1u))) anchored = 0;
    else if (mid_valid) {
        middle_anchor = mid_error;
        anchor_tick = g_control_ticks;
        anchored = 1;
    }
    *usable = 1;
    if (mid_valid) return mid_error;
    /* 中排看到两簇黑点时，按前排选中的线挑选较近的一簇。
     * 相邻的两个探头按簇中心计算；等距、全黑或前排不清晰时用短时估计。 */
    if (past && mid_mask && mid_mask != 15u &&
        (mid_mask & (mid_mask << 1) & (mid_mask << 2)) == 0u) {
        int16_t best = 0, nearest = 1000;
        uint8_t i = 0, tied = 0;
        while (i < 4u) {
            uint8_t first = i;
            int16_t pos, distance;
            if (!(mid_mask & (1u << i))) { i++; continue; }
            while (i < 4u && (mid_mask & (1u << i))) i++;
            pos = 50 * (first + i - 1) - 150;
            distance = abs_i16(pos - past->error);
            if (distance < nearest) { nearest = distance; best = pos; tied = 0; }
            else if (distance == nearest) tied = 1;
        }
        if (!tied) return best;
    }
    /* 车头正压线而底盘中部全白：按最近一次两排位置差判断偏斜方向。
     * 两排均居中后中排丢线，也可能只是黑线落在两内探头之间。 */
    if (anchored && age < MID_PREDICT_TICKS) {
        estimate = middle_anchor;
        return (int16_t)((int32_t)estimate * (int32_t)(MID_PREDICT_TICKS - age) /
                         (int32_t)MID_PREDICT_TICKS);
    }
    anchored = 0;
    *usable = 0;
    return 0;
}

/* 读这一大段时，沿一次 10 ms 控制周期往下看：先采两排探头与超声波，再决定谁控制轮子，最后计算、限幅并发送左右轮令。
 * 函数里的 static 局部变量会记住上一拍，普通局部变量每次调用重新计算。 */
/* 调度器用此时间戳给轮速命令与编码器查询留出不同的发送时隙。 */
static uint32_t avoid_command_tick;
static uint8_t finish_approach;

/* 速度帧和查询帧共用USART1。避障期间错开发送，连续改速时也不能饿死查询。
 * S6等待舵机回正和编码器恢复时继续发查询，不能等车轮先动起来。 */
static uint8_t encoder_query_due(uint32_t now, uint32_t last_request)
{
    uint8_t waiting = avoid_can_wait_encoder(g_car.avoid.state);
    uint32_t since_request = now - last_request;
    uint32_t retry_ms = g_car.avoid.state == AVOID_INWARD ? 200u : AVOID_ENCODER_TIMEOUT_MS;
    uint32_t interval = 100u;
    if (g_car.track.phase == END_DRIVE || (finish_approach && g_car.avoid.state == AVOID_NORMAL)) interval = 20u;
    else if (waiting && now - g_car.avoid.encoder_tick >= retry_ms / CONTROL_PERIOD_MS)
        interval = 70u;
    if (since_request < interval / CONTROL_PERIOD_MS) return 0;
    return !waiting || now != avoid_command_tick || since_request >= 130u / CONTROL_PERIOD_MS;
}


/* USART1 用 DMA 发送轮令。改变至少 2 个单位才重发，
 * 持续相同的指令每 100 ms 保活，停车总是优先。 */
static void send_wheel_command(int16_t left, int16_t right)
{
    static int16_t last_left, last_right;
    static uint32_t last_tick;
    static uint8_t sent;
    int16_t delta_l = (int16_t)(left - last_left);
    int16_t delta_r = (int16_t)(right - last_right);

    if (!sent ||
        (delta_l < 0 ? -delta_l : delta_l) >= 2 ||
        (delta_r < 0 ? -delta_r : delta_r) >= 2 ||
        (left == 0 && right == 0 && (last_left || last_right)) ||
        g_control_ticks - last_tick >= 100u / CONTROL_PERIOD_MS) {
        at8236_set_speed_all(left, right);
        last_left = left;
        last_right = right;
        last_tick = g_control_ticks;
        sent = 1;
    }
}

/* 均为每个10ms控制周期的指令增量。安全停车不经过斜坡。 */
static int16_t approach_command(int16_t current, int16_t goal, int16_t rise, int16_t fall)
{
    if (goal > current + rise) return current + rise;
    if (goal < current - fall) return current - fall;
    return goal;
}

/* 同一套规则用于左右两轮。direction 为 -1 表示左轮，+1 表示右轮。 */
static int16_t ramp_wheel(int16_t current, int16_t goal, int8_t direction,
                          int8_t corner, uint8_t branch, uint8_t rolling,
                          uint8_t road_side, uint8_t connector)
{
    int16_t rise = OUTPUT_RAMP_ACCEL;
    int16_t fall = OUTPUT_RAMP_DECEL;
    if (current < 0 && goal > 0) rise = rolling ? 18 : 12;
    else if (corner) rise += 2;
    if (corner == direction && branch) fall = BRANCH_INNER_STEP;
    if (connector && !corner && current > TRACK_REFERENCE_SPEED) fall = 16;
    if (road_side & (direction < 0 ? 3u : 24u)) fall = 14;
    return approach_command(current, goal, rise, fall);
}

/* 入环和出环共用同一分叉证据：当前仍见左支，最近五拍三次分叉，
 * 或连续两拍分叉。调用者各自决定在哪个路线阶段开始投票。 */
static uint8_t ring_fork_seen(uint8_t *history, uint8_t split, uint8_t front)
{
    uint8_t remaining;
    *history = ((*history << 1) | (split != 0)) & 31u;
    remaining = *history & (*history - 1u);
    return (front & 3u) && ((remaining & (remaining - 1u)) || (*history & 3u) == 3u);
}

/* 每次连续观察到同侧窄线，从首次观察的节拍计算附加半差速。
 * 中央见黑、空白、分叉、换边或中间跳过控制拍，都从零重新计时。 */
static int16_t line_turn_ramp(uint8_t front, uint32_t tick)
{
    static int8_t previous_side;
    static uint32_t started, last_tick;
    int8_t side = 0;
    uint32_t age;
    if (front && !(front & ~3u)) side = 1;
    if (front && !(front & ~24u)) side = -1;
    if (!side || side != previous_side || tick - last_tick != 1u) started = tick;
    previous_side = side;
    last_tick = tick;
    age = tick - started;
    if (age >= (LINE_TURN_RAMP_MAX * 1000u) / (CONTROL_PERIOD_MS * LINE_TURN_RAMP_PER_SEC))
        return side * (int16_t)LINE_TURN_RAMP_MAX;
    return side * (int16_t)(age * CONTROL_PERIOD_MS * LINE_TURN_RAMP_PER_SEC / 1000u);
}

static void control_step(void)
{
    static uint8_t missing = 0, fault = 0;
    static uint8_t previous_stop = 1; /* 急弯回正时两轮可以瞬间为零，仍属于循迹 */
    static uint8_t shown_fault = 0;
    const char *ring_event = 0;
    static uint8_t found_count = 0, was_running = 0;
    static uint32_t missing_since = 0;
    static uint8_t wide = 0;
    static int8_t corner = 0, corner_candidate = 0;
    enum { ROAD_DIFF_PERCENT = 125 };
    static uint8_t corner_count = 0, corner_center = 0;
    static uint32_t corner_since = 0;
    static uint8_t gap_memory_valid;
    static uint32_t gap_line_tick;
    static uint16_t turn_white_ticks; /* 仅累计本次急转中连续全白的时间。 */
    static uint8_t inner_votes;
    static int8_t inner_side;
    static uint8_t monitored_turn;
    uint8_t previous_turn = monitored_turn;
    static uint8_t centered_ticks = 0, speed_ticks = 0;
    uint8_t inner_speed;
    static int16_t arc_steer = 0; /* 普通圆弧使用的差速，单位为最终轮速单位 */
    static int16_t curve_memory = 0; /* 带8位小数的环内半差速偏置 */
    int8_t candidate;
    static int16_t last_steer = 0, output_left = 0, output_right = 0;
    int16_t middle_position;
    uint8_t middle_usable;
    const front_record_t *past;
    path_motion_t motion;
    static int8_t direction = 0;
    uint32_t elapsed = 0;
    int16_t base = 0, steer = 0, left, right, magnitude, target;
    int16_t previous_left = output_left, previous_right = output_right;
    uint8_t stop = 0, hold_output = 0;
    static uint8_t exit_guard = 0;
    static uint32_t exit_tick = 0;
    uint8_t follow_center = 0;
    uint8_t direct_steer = 0;
    uint8_t tangent_guard = 0;
    enum { ZONE_CRUISE, ZONE_CORNER, ZONE_JUNCTION, ZONE_RING, ZONE_FINISH };
    static uint8_t previous_zone;
    uint8_t zone;
    uint8_t ordinary_arc = 0, road_curve = 0, rolling_corner = 0;
    uint8_t cruise_allowed = 0;
    uint8_t rolling_loop = 0, small_loop = 0;
    static uint8_t loop_tail;
    static uint32_t bend_tick;
    static int16_t bend_trim;
    static uint32_t last_exit_fork_mm;
    static uint32_t handoff_mm, handoff_tick;
    static uint8_t filter_old_entry;
    static uint32_t connector_start, connector_motion_mm, connector_motion_tick;
    /* 下圆和上交点之间有直道。只有真实走过稳定单线才开放下一个交点。 */
    static uint8_t connector_line_ticks, connector_line_seen;
    static uint8_t straight_votes;
    static uint8_t obstacle_nearby;
    static uint32_t obstacle_seen;
    uint8_t on_loop = 0;
    static uint8_t wide_clear, branch_lock, left_old_line;
    static uint8_t crossing, crossing_armed = 1, clear_count;
    static uint32_t crossing_start;
    static uint8_t crossed_straight_ticks;
    static uint8_t entry_centered;
    static uint8_t leaving_loop, exit_centered, exit_side_ticks;
    static uint8_t exit_front_centered;
    static int8_t exit_side;
    static int16_t exit_last_offset, lower_exit_steer;
    static int8_t exit_heading_side;
    static uint8_t exit_heading_votes;
    static uint32_t exit_line_tick;
    static uint8_t exit_front_blank_ticks;
    static uint8_t exit_seek_ticks, exit_seek_center;
    /* 固定赛道，从左端出发：起点十字、下圆入口/出口、上环交点两次、
     * 返回起点十字、终点块。每次横线通过后仍需重新看到中心才重新使能。 */
    /* 九个名称按赛道行驶顺序排列。
     * IN 和 OUT 表示当前等待的入口或出口，例如进入上环后等待出环，所以 route 取 UPPER_OUT。
     * route++ 是推进赛道阶段，不表示小车已转过某个角度。 */
    enum { START_X, LOWER_FIRST, LOWER_CLEAR, LOWER_IN, LOWER_OUT, UPPER_IN, UPPER_OUT, RETURN_X, FINISH_BLOCK };
    static uint32_t junction_origin_mm;
    static uint8_t route = START_X;
    static uint8_t departed_ticks, sweep_bits, final_display;
    static uint32_t sweep_start;
    uint8_t transverse = 0;
    static uint8_t tangent_ticks, tangent_history;
    static uint8_t loop_entered, loop_clear, loop_exit_armed;
    enum { WAIT_REAR_FORK, CLEAR_REAR_FORK, WAIT_FRONT_FORK };
    static uint8_t fork_phase, fork_clear_ticks;
    static uint32_t rear_fork_mm;
    static uint8_t rear_arc_seen;
    static uint8_t ring_noise_hold;
    static uint8_t near_lower_tangent;
    static uint8_t branch_turn_ticks;
    static uint32_t lower_entry_tick, lower_entry_frame;
    /* 入圆时刻左右前轮累计计数：两者之差就是车身转过的弧长（=轮距×转角）。
     * lower_entry_mm 只在某一路前轮没有回传时用作退路门槛。 */
    static uint32_t lower_entry_mm, lower_entry_outer, lower_entry_inner;
    uint8_t committing;
    uint8_t mask, fork, cross_pattern, inner_entry;
    static uint8_t junction_slow_ticks, junction_votes, entry_votes;
    static uint8_t exit_fork_votes;
    uint8_t exit_fork_seen = 0;
    static uint32_t consumed_x;
    uint8_t diagonal_cross = 0;
    static uint8_t left_wide_history, right_wide_history;
    uint8_t junction;
    run_state_t state;

    uint8_t sampled_mask = sensor_sample();
    uint8_t physical_mask = sampled_mask;
    uint8_t groups, split_left, single_line;
    static uint8_t front_center_age = 255u;
    static uint8_t last_front_raw;
    static uint32_t stop_sent_tick;
    uint8_t center_to_black = last_front_raw == 4u && front_sample_now == 31u;
    static uint8_t approach_ticks;
    uint8_t hold_return = 0, return_ready = 0;
    int16_t echo;


    static uint32_t finish_l, finish_r, finish_tick, progress_tick, last_common;
    static uint32_t frame_seen, frame_tick, edge_tick, origin_tick, origin_frame;
    static uint32_t before_l, before_r;
    static uint8_t origin_pending, stop_retries;
    static int16_t pass_speed;
    static uint8_t end_ready, narrow_count, wide_count;
    static uint32_t narrow_origin;
    static int16_t parking_yaw, parking_trim;
    static uint8_t yaw_age;
    uint8_t block_seen = 0;
    last_front_raw = front_sample_now;
    if (g_car.track.phase == END_STOPPED) {
        if (g_control_ticks - stop_sent_tick >= (stop_retries ? 20u : 100u) / CONTROL_PERIOD_MS) {
            if (stop_retries) stop_retries--;
            at8236_set_speed_all(0, 0);
            stop_sent_tick = g_control_ticks;
        }
        return;
    }
    echo = ultrasonic_poll(g_control_ticks);
    servo_scan_step(g_control_ticks, echo); /* 停车扫描状态机，非阻塞 */
    {
        /* 行驶中右侧雷达：默认已关闭（SERVO_RADAR_ENABLE=0）。 */
        uint8_t radar_allow = (uint8_t)(g_car.track.state == RUN_LINEFOLLOW &&
            g_car.avoid.state == AVOID_NORMAL &&
            !g_car.avoid.ahead && !obstacle_nearby && !servo_scan_active() &&
            (ultrasonic_get_distance_cm() == 0u ||
             ultrasonic_get_distance_cm() >= SERVO_RADAR_MIN_CLEAR_CM));
        servo_radar_step(g_control_ticks, echo, radar_allow);
    }
    /* 绕障扫掠：从标定的正前角向右分步扫描，整趟结果交给避障。 */
    int16_t sweep_side = servo_sweep_step(g_control_ticks, echo);
    {
        int16_t sweep_min;
        uint8_t sweep_deg;
        if (servo_sweep_take_cycle(&sweep_min, &sweep_deg)) {
            g_car.avoid.sweep_cycle_min_cm = sweep_min;
            /* 到达右端后才计一次完整右扫。返回正前的半程不重复计净空。 */
            g_car.avoid.sweep_cycle_done = servo_get_angle() == SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG;
#if USE_BLUETOOTH
            bluetooth_report_sweep(sweep_min, sweep_deg);
#endif
        }
    }
    /* 只有扫描/扫掠/雷达真正占用舵机时才丢弃回波；单纯切角稳定
     * 不再让车盲开，否则会出现 CM 有变化但避障 ST 一直为 0。 */
    uint8_t servo_busy = (uint8_t)(servo_scan_active() || servo_sweep_active() ||
                                   servo_radar_active());
    {
        int16_t side_echo = servo_sweep_active() ? sweep_side : echo;
        g_car.avoid.side_cm = -1;
        if ((g_car.avoid.state == AVOID_PARALLEL || g_car.avoid.state == AVOID_BYPASS) &&
            (servo_sweep_active() || servo_side_ready()))
            g_car.avoid.side_cm = side_echo;
        if (servo_busy || !servo_at_front()) echo = -1;
#if USE_BLUETOOTH
        /* 绕障平行/越障段向右看障碍时，把侧向距离上报便于观察。 */
        if (servo_busy && side_echo > 0 &&
            (g_car.avoid.state == AVOID_PARALLEL || g_car.avoid.state == AVOID_BYPASS)) {
            static uint32_t side_report_tick;
            if (g_control_ticks - side_report_tick >= 200u / CONTROL_PERIOD_MS) {
                side_report_tick = g_control_ticks;
                bluetooth_report_side(side_echo);
            }
        }
#else
        (void)side_echo;
#endif
    }
    /* 正常循迹时手动把舵机转离正前会自动回正；绕障的右侧观望不受影响。 */
    if (g_car.track.state == RUN_LINEFOLLOW && g_car.avoid.state == AVOID_NORMAL &&
        !servo_radar_active() && !servo_scan_active() && !servo_at_front())
        servo_set_angle(SERVO_FRONT_DEG);

    uint8_t rejoining = g_car.avoid.handoff_guard &&
        g_control_ticks - g_car.avoid.handoff_tick < AVOID_HANDOFF_MS / CONTROL_PERIOD_MS;
    if (servo_busy) {
        /* 扫描/雷达/扫掠时的距离不代表前方障碍，不能污染障碍记忆。 */
        obstacle_nearby = 0;
        obstacle_seen = g_control_ticks;
    } else if (echo > 0 && echo <= OBSTACLE_STOP_CM) {
        obstacle_nearby = 1;
        obstacle_seen = g_control_ticks;

    } else if (g_control_ticks - obstacle_seen > 1500u / CONTROL_PERIOD_MS)
        obstacle_nearby = 0;
    monitored_turn = 0;
    odom_update(&g_car.odom, at8236_encoder_total(AT8236_CH_FL));
    odom_tick(&g_car.odom);
    /* 最后十字后提前提高编码器查询频率。只在完整累计帧到达时更新时间。 */
    finish_approach = route == FINISH_BLOCK && !fault && g_car.track.phase == END_WAIT;
    if (frame_seen != at8236_encoder_frame()) {
        frame_seen = at8236_encoder_frame();
        frame_tick = g_control_ticks;
    }
    /* 同一横线的尾缘可能重复全黑。先连续见到中央附近的窄线，
     * 有行程时约15mm即可离开十字；编码器更新慢时用100ms兜底。 */
    if (route == FINISH_BLOCK && !fault && g_car.avoid.state == AVOID_NORMAL && !rejoining) {
        uint8_t f = front_sample_now;
        uint8_t white = 31u ^ f;
        /* 前排相对中排更靠右见线，表示车头左偏。只使用入区前的窄线，
         * 不让停止区自身的宽黑块改变目标航向。 */
        if (g_car.track.phase == END_WAIT && mid_valid &&
            (f==2u || f==4u || f==6u || f==8u || f==12u)) {
            int16_t front = f==2u ? -100 : f==8u ? 100 : f==6u ? -50 : f==12u ? 50 : 0;
            parking_yaw = (3*parking_yaw + front - mid_error)/4;
            yaw_age = 0;
        } else if (yaw_age < 10u) yaw_age++;
        else if (g_car.track.phase == END_WAIT) parking_yaw = 0;
        if (!end_ready) {
            if (f==2u || f==4u || f==6u || f==8u || f==12u) {
                if (!narrow_count) narrow_origin = g_car.odom.distance_mm;
                narrow_count++;
                if (narrow_count >= 5u && (g_car.odom.distance_mm - narrow_origin >= 15u ||
                    narrow_count * CONTROL_PERIOD_MS >= 100u)) {
                    end_ready = 1;
                    missing = corner = wide = exit_guard = 0;
                    arc_steer = last_steer = curve_memory = 0;
                    pid_reset_state(&g_car.pid);
                }
            } else narrow_count = 0;
        } else {
            /* 新黑块允许斜着进入。全黑当拍确认，漏一路则连续两拍确认。 */
            if (!(white & (white-1u))) {
                /* 斜入时以首次四路见黑为前缘，第二拍只负责确认。 */
                if (!wide_count && g_car.track.phase == END_WAIT) {
                    finish_l = (uint32_t)at8236_encoder_total(AT8236_CH_FL);
                    finish_r = (uint32_t)at8236_encoder_total(AT8236_CH_FR);
                    edge_tick = g_control_ticks;
                    origin_tick = frame_tick;
                    origin_frame = frame_seen;
                }
                if (wide_count < 2u) wide_count++;
                block_seen = f == 31u || wide_count >= 2u;
            } else wide_count = 0;
        }
    } else narrow_count = wide_count = 0;
    /* 只在通过最后十字、重新接上窄线后识别停止区。 */
    if (block_seen && g_car.track.phase == END_WAIT && g_car.track.state == RUN_LINEFOLLOW) {
        g_car.track.phase = END_DRIVE;
        finish_tick = progress_tick = g_control_ticks;
        before_l = before_r = 0;
        origin_pending = origin_tick != edge_tick;
        finish_approach = 0;
        last_common = 0;
        parking_trim = 0;
        if (abs_i16(parking_yaw)<25) parking_yaw=0;
        if (parking_yaw>50) parking_yaw=50;
        if (parking_yaw< -50) parking_yaw=-50;
    }
    if (g_car.track.phase == END_DRIVE) {
        uint32_t dl = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FL), finish_l);
        uint32_t dr = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), finish_r);
        uint32_t pair, common;
        uint8_t reached;
        /* 用黑块前后的两帧估计触发前已走的脉冲，兼容反向计数和回绕。 */
        if (origin_pending && frame_seen != origin_frame && frame_tick != origin_tick) {
            uint32_t age = edge_tick - origin_tick;
            uint32_t span = frame_tick - origin_tick;
            if (age <= span && span <= 150u / CONTROL_PERIOD_MS) {
                before_l = dl * age / span;
                before_r = dr * age / span;
                origin_pending = 0;
            }
        }
        dl = dl > before_l ? dl - before_l : 0;
        dr = dr > before_r ? dr - before_r : 0;
        pair = dl + dr;
        reached = !origin_pending && pair >= PAIR_COUNTS(FINISH_RUN_MM) && dl && dr;
        /* 用较慢一侧检查进展，避免单轮空转时另一侧一直不动。 */
        common = dl < dr ? dl : dr;
        if (common > last_common) { last_common = common; progress_tick = g_control_ticks; }
        /* 低速接近目标，前方近障、编码器停更或超时都禁止继续盲走。 */
        if (!reached && !obstacle_nearby &&
            g_control_ticks - frame_tick < 150u / CONTROL_PERIOD_MS &&
            (!origin_pending || g_control_ticks - origin_tick < 150u / CONTROL_PERIOD_MS) &&
            g_control_ticks - progress_tick < AVOID_ENCODER_TIMEOUT_MS / CONTROL_PERIOD_MS &&
            g_control_ticks - finish_tick < 3000u / CONTROL_PERIOD_MS) {
            const int16_t approach = BASE_SPEED_ALIGN;
            /* 误差100约15mm。由轮距和两排间距估计所需左右轮程差，
             * 上限约9mm。右轮超前时加快左轮，平均指令保持130。 */
            int32_t goal = (int32_t)parking_yaw * 15 * (int32_t)AVOID_TRACK_MM *
                (int32_t)ENCODER_COUNTS_PER_WHEEL_REV /
                (100 * (int32_t)SENSOR_ROW_GAP_MM * (int32_t)WHEEL_CIRCUMFERENCE_MM_Q);
            int32_t error = goal + (int32_t)dr - (int32_t)dl;
            int16_t trim = (int16_t)(error > 80 ? 16 : error < -80 ? -16 : error / 5);
            if (origin_pending || !dl || !dr) trim=0;
            if (trim > parking_trim+3) trim=parking_trim+3;
            if (trim < parking_trim-3) trim=parking_trim-3;
            parking_trim=trim;
            send_wheel_command(approach+trim, approach-trim);
            if (finish_tick == g_control_ticks) oled_show_status("END","RUN");
            send_telemetry_if_due(0,-trim,approach,approach+trim,approach-trim,
                                  sampled_mask,route,0);
            return;
        }
        at8236_set_speed_all(0, 0);
        stop_retries = 3u;
        g_car.track.phase = END_STOPPED;
        stop_sent_tick = g_control_ticks;
        g_car.track.state = reached ? RUN_FINISH : RUN_IDLE;
        if (reached) {
            g_car.track.finish_time_ms = g_car.odom.time_ms;
            g_car.track.finish_dist_mm = g_car.odom.distance_mm;
        }
        send_telemetry_if_due(0,0,0,0,0,sampled_mask,route,1);
        signal_led_on();
        oled_show_status("STOP", reached ? "END" : obstacle_nearby ? "NEAR" :
            (origin_pending || g_control_ticks-frame_tick >= 150u/CONTROL_PERIOD_MS) ? "NO ENC" : "NO MOVE");
        return;
    }
    /* 进入十字前记录普通循迹的车身前进量，左右等速穿越，不强推到480。 */
    if (route == START_X && !crossing && !leaving_loop &&
        !approach_ticks && !obstacle_nearby && !rejoining &&
        previous_left > 0 && previous_right > 0 &&
        (front_sample_now == 4u || center_to_black || !pass_speed))
        pass_speed = (previous_left + previous_right) / 2;
    /* 避障须在分叉计数、终点识别和丢线计时之前接管。绕行时仍采集两排
     * 探头、里程和遥测，但轮子在白地上的时间不计入正常循迹的丢线超时。 */
    if (!fault && g_car.track.state == RUN_LINEFOLLOW &&
        (g_car.avoid.state != AVOID_NORMAL || g_car.avoid.ahead || echo > 0)) {
        sensor_t raw_line = g_car.sensor;

        uint8_t entering = g_car.avoid.state == AVOID_NORMAL;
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
              output_left > 0 && output_right > 0));
        sensor_select(&raw_line, physical_mask);
        /* 正前方新近障回波可直接进入双回波确认，不依赖前中排线型。
         * 远距离无线段接近仍使用上面的路线判据。 */
        if (echo > 0 && echo <= (int16_t)OBSTACLE_STOP_CM) eligible = 1;
        if (avoid_step(&g_car.avoid, g_control_ticks, echo, eligible, &raw_line,
                       &output_left, &output_right)) {
            g_car.sensor = raw_line;
            straight_votes = 0;
            previous_stop = 1;
            gap_memory_valid = 0;
            front_at_middle(&raw_line, PATH_RESET);
            arc_steer = curve_memory = last_steer = 0;
            missing = found_count = corner_count = centered_ticks = speed_ticks = 0;
            x_enabled = 0;
            left_wide_history = right_wide_history = junction_votes = entry_votes = 0;
            exit_fork_votes = fork_clear_ticks = 0;
            front_center_age = 255u;
            direction = 0;
            pid_reset_state(&g_car.pid);
            /* 改速及停车立即发送。同一轮令每100ms保活，留出板端处理查询的时间。 */
            if (entering || previous_left != output_left || previous_right != output_right ||
                g_control_ticks - avoid_command_tick >=
                    ((avoid_can_wait_encoder(g_car.avoid.state) && !output_left && !output_right &&
                      g_control_ticks - g_car.avoid.encoder_tick > AVOID_ENCODER_TIMEOUT_MS / CONTROL_PERIOD_MS)
                     ? 250u : 100u) / CONTROL_PERIOD_MS) {
                at8236_set_speed_all(output_left, output_right);
                avoid_command_tick = g_control_ticks;
            }
            send_telemetry_if_due(raw_line.error, (output_right-output_left)/2,
                (output_left+output_right)/2, output_left, output_right, physical_mask,
                route, g_car.avoid.state == AVOID_FAILED);
            if (g_car.avoid.state == AVOID_FAILED) {
                static uint32_t fault_page_tick;
                static uint8_t fault_page;
                if (!shown_fault) {
                    fault_page_tick = g_control_ticks;
                    fault_page = 0;
                    oled_show_avoid_fault(g_car.avoid.failure, g_car.avoid.failed_stage,
                        at8236_requests() - g_car.avoid.stage_requests,
                        at8236_encoder_frame() - g_car.avoid.stage_frames,
                        at8236_rx_bytes() - g_car.avoid.stage_bytes,
                        at8236_rx_errors() - g_car.avoid.stage_errors,
                        previous_left, previous_right);
                }
                if (g_car.avoid.failure && g_car.avoid.failure[0] == 'E' &&
                    g_control_ticks - fault_page_tick >= 2000u / CONTROL_PERIOD_MS) {
                    fault_page_tick = g_control_ticks;
                    fault_page ^= 1u;
                    if (fault_page) oled_show_encoder_jump(g_car.avoid.start_l, g_car.avoid.jump_l,
                        g_car.avoid.start_r, g_car.avoid.jump_r);
                    else oled_show_status("V3 ENC JUMP", "0=START 1=FAULT");
                }
                shown_fault = 4;
            } else update_oled_if_due(raw_line.error, output_left, output_right);
            return;
        }
        if (!entering && g_car.avoid.handoff_guard) {
            /* avoid_step交还控制权时输出参数可能已清零；循迹斜坡应从
             * 驱动板上一拍实际收到的轮速接续，避免回线上凭空从零起步。 */
            output_left = previous_left;
            output_right = previous_right;
            rejoining = 1;
        }
    }
    /* 下圆出口只用左二、中央、右二选线；完整五位仍用于终点与遥测。 */
    if (route == UPPER_IN && (crossing || leaving_loop)) physical_mask &= 0x0Eu;
    /* 普通循迹刚接管时仍可能跨在原入口。只在这一排间距内选取
     * 靠直线的一簇；保留真实单侧窄线，下一处普通弯仍能及时纠偏。 */
    if (filter_old_entry) {
        if (route != UPPER_IN || g_car.odom.distance_mm - handoff_mm >= SENSOR_ROW_GAP_MM ||
            (g_control_ticks - handoff_tick) * CONTROL_PERIOD_MS >= 3000u)
            filter_old_entry = 0;
        else if (physical_mask == 5u || physical_mask == 20u || physical_mask == 21u)
            physical_mask = 4u;
        else if (physical_mask == 18u || physical_mask == 22u)
            physical_mask &= 6u;
    }
    mask = physical_mask;
    if (mask == 0x04u) front_center_age = 0;
    else if (front_center_age < 255u) front_center_age++;
    /* 每一簇连续黑点仅保留最低位。单线从中央扫到左右时仍是一簇。 */
    /* 位运算示例：若五位 mask 为 00111，mask 左移一位变成 01110。
     * 与移位值的反码相与得到 00001，即这一片连续黑点的起始位。
     * 出现两个起始位说明图上有两簇黑点。 */
    groups = mask & ~(mask << 1);
    single_line = groups && !(groups & (groups - 1u)) &&
                  !(mask & (mask << 1) & (mask << 2));
    /* 左边有弧线、中央或右边有底边，两者之间有白点。
     * 切点粘连时允许左三点连续黑，但须有最近80ms的前排居中证据。 */
    split_left = (mask & 3u) && (mask & 0x1cu) &&
                 ((groups & (groups - 1u)) ||
                  ((mask & 7u) == 7u && !(mask & 0x10u) && front_center_age < 8u));
    /* 从地图左向右，圆的两个切点都在车身左侧。第一个沿底边走，
     * 等侧线真正释放才开放第二个入口，不能把同一片黑线数两次。 */
    if (route == LOWER_FIRST && crossing_armed && !exit_guard && !crossing) {
        tangent_history=(uint8_t)(((tangent_history<<1) | !!split_left) & 15u);
        if (split_left) {
            /* 四拍里允许一拍探头落进间隙。 */
            if (((tangent_history & 3u) == 3u && (groups & (groups - 1u))) || tangent_history==7u || tangent_history==11u || tangent_history==13u || tangent_history==15u) {
                route = LOWER_CLEAR;
                tangent_ticks = 0;
            }
            /* 继续跟右边的底线，保留车身偏离时的纠偏信息。 */
            mask &= 0x1cu;
        } else tangent_ticks = 0;
    } else if (route == LOWER_CLEAR) {
        if (single_line) {
            if (++tangent_ticks >= 3u) {
                route = LOWER_IN;
                tangent_ticks = 0;
            }
        } else tangent_ticks = 0;
        if (split_left) mask &= 0x1cu;
    }
    /* 入口选左支。进入下圆后保留全部五位，直到确认 RING OUT。 */
    if (split_left && route == LOWER_IN && crossing_armed && !crossing && !exit_guard) {
        mask &= 3u;
    }
    if (route != LOWER_OUT) near_lower_tangent = 0;
    else if (loop_exit_armed) {
        uint32_t outer = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), lower_entry_outer);
        uint32_t inner = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FL), lower_entry_inner);
        uint32_t outer_full = LOWER_TANGENT_COUNTS(LOWER_RING_RADIUS_MM + AVOID_TRACK_MM / 2u);
        uint32_t inner_full = LOWER_TANGENT_COUNTS(LOWER_RING_RADIUS_MM - AVOID_TRACK_MM / 2u);
        uint32_t turn = outer > inner ? outer - inner : 0;
        /* 接近整圈后释放环内最小轮差；该轮程标记不批准出岛。
         * 两轮各自都已走够时，可补偿轮程差低估转角。 */
        if ((inner && outer && turn >= LOWER_TANGENT_COUNTS(AVOID_TRACK_MM)) ||
            ((!inner || inner >= inner_full) && outer >= outer_full) ||
            (!outer && inner >= inner_full))
            near_lower_tangent = 1;
    }
    /* 横扫后方直线时，宽黑、分簇、右侧和短暂中央单线可交替出现。
     * 每次再次见到歧义线型，重新等待120ms；只对白地不续期。 */
    if (route != LOWER_OUT || !loop_exit_armed) ring_noise_hold = 0;
    else if (physical_mask && (!single_line || (physical_mask & 16u)))
        ring_noise_hold = 120u / CONTROL_PERIOD_MS;
    else if (ring_noise_hold) ring_noise_hold--;
    sensor_select(&g_car.sensor, mask);
    /* Ω切点两条黑线可能相贴。中心和恰好一侧外沿同时有效即可候选，
     * 左右方向由下面的连续采样确认，不要求中间出现白色间隔。 */
    fork = (mask & 0x04u) && ((mask & 0x11u) == 0x01u ||
                               (mask & 0x11u) == 0x10u);
    /* 斜穿横线可能依次看到左三路、右三路，两端从未同时压线。
     * 留存最近8次前排原始滤波结果；两侧各至少出现两次才算横扫。
     * 普通弯持续只有一侧压线，不会仅凭时间升级成十字。 */
    left_wide_history = (uint8_t)((left_wide_history << 1) | ((physical_mask & 23u) == 7u));
    right_wide_history = (uint8_t)((right_wide_history << 1) | ((physical_mask & 29u) == 28u));
    cross_pattern = ((physical_mask & 0x15u) == 0x15u || physical_mask == 27u) ||
                    ((left_wide_history & (left_wide_history - 1u)) &&
                     (right_wide_history & (right_wide_history - 1u)) &&
                     physical_mask);
    if (previous_stop || fault || missing || (g_car.sensor.lost && !corner) ||
        g_car.avoid.state != AVOID_NORMAL || (output_left < 0 && output_right < 0)) motion = PATH_RESET;
    else if (output_left <= 0 || output_right <= 0 || (corner && !branch_lock)) motion = PATH_TURN;
    else motion = PATH_FORWARD;
    past = front_at_middle(&g_car.sensor, motion);
    if (past) {
        g_car.path_matches++;
        if (past->before_turn) g_car.path_resumed++;
    }
    middle_position = estimate_middle(&g_car.sensor, past, &middle_usable);
    /* 前排居中时逐拍提速，偏离时逐拍回落，
     * 避免一次漏检就把直行速度切到最低。外侧压线则由本拍误差直接限速。 */
    /* 中央一路连续压线即可累计居中；中排偏一点不再清零，
     * 否则实车中排未接/略偏时永远达不到绕障条件。 */
    if (g_car.sensor.raw == 0x04u) {
        if (centered_ticks < ARC_CENTER_TICKS) centered_ticks++;
    } else if (centered_ticks) centered_ticks--;
    /* 速度和居中证据分别计数，内探头只改变转向误差。 */
    inner_speed = physical_mask == 2u || physical_mask == 8u;
    if (inner_speed || physical_mask == 4u || physical_mask == 6u || physical_mask == 12u) {
        if (speed_ticks < ARC_CENTER_TICKS) speed_ticks++;
    } else if (speed_ticks) speed_ticks--;
    state = track_step(&g_car.track, g_car.odom.time_ms, servo_scan_active());
    /* 上圈出口、最后十字和终点用同一组横扫证据。一次只记一个地标：
     * 已走离上一地标的窄线后，从外侧探头起累计短窗口内真正扫过的位。 */
    if (state == RUN_LINEFOLLOW && !fault && route >= UPPER_OUT && !loop_tail) {
        uint8_t bits = front_sample_now;
        uint8_t white_bits = (uint8_t)(31u ^ bits);
        /* Do not count the tail of the upper X as the final crossing.
         * Require a narrow approach and separation on every detection path. */
        return_ready = route == RETURN_X && !crossing && !rejoining &&
            departed_ticks >= 8u &&
            (g_car.odom.distance_mm - junction_origin_mm >= 100u ||
             (g_control_ticks-crossing_start)*CONTROL_PERIOD_MS >= 900u);
        /* 下方十字可能先出现 00111、01110、11100 或分开的黑点。
         * 等四路全黑才保速已经太迟。仅返程离开上交点后，允许沿
         * 最近一次直行速度短暂跨过横线前缘，不提前判定终点区。
         * 只要全白、近障或出现明确的单侧窄线，就交回原控制器。 */
        if (route == RETURN_X && !crossing && !leaving_loop && !rejoining &&
            !obstacle_nearby && departed_ticks >= 8u && !corner &&
            previous_left > 0 && previous_right > 0) {
            uint8_t wide_edge = (bits & 4u) && ((bits & 17u) || bits == 14u);
            if (wide_edge &&
                g_car.odom.distance_mm - junction_origin_mm >= 100u) {
                if (approach_ticks < 250u / CONTROL_PERIOD_MS) {
                    approach_ticks++;
                    hold_return = 1;
                }
            } else approach_ticks = 0;
        } else approach_ticks = 0;
        /* 出了上圈，下一处宽横线就是最后十字。即使五路中恰有一路
         * 漏黑，也在本拍锁住直行；不能再用剩下的黑点计算偏转。 */
        if (return_ready && !leaving_loop &&
            !(white_bits & (white_bits - 1u))) {
            route = FINISH_BLOCK;
            departed_ticks = sweep_bits = 0;
            corner = missing = 0;
        }
        if (bits && !(bits & 17u) && bits != 14u && departed_ticks < 8u)
            departed_ticks++;
        else if (departed_ticks < 8u) departed_ticks = 0;
        if (return_ready && !leaving_loop) {
            if (g_control_ticks - sweep_start > 250u / CONTROL_PERIOD_MS) sweep_bits = 0;
            if (!sweep_bits && (bits & 17u)) sweep_start = g_control_ticks;
            if (sweep_bits || (bits & 17u)) sweep_bits |= bits;
            transverse = sweep_bits == 31u;
        }
        if (route == FINISH_BLOCK && !end_ready) {
            /* 漏掉第三块时仍保留全白保护，报告丢线而非到达终点。 */
            if (bits) missing = 0;
            else if (!missing) { missing = 1; missing_since = g_control_ticks; }
            else if (g_control_ticks - missing_since >= 1000u / CONTROL_PERIOD_MS) {
                fault = stop = 1;
                output_left = output_right = 0;
                goto publish_wheels;
            }
            goto publish_wheels; /* 终点直道统一在下发前决定轮速。 */
        }
    }
    if (fault || state == RUN_IDLE || state == RUN_FINISH) {
        stop = 1;
        was_running = 0;
    } else {
        if (!was_running) {
            pid_reset_state(&g_car.pid);
            was_running = 1;
        }
        /* 一次全黑只触发一次直行；持续黑区不能不断重启计时。
         * 直行期间仍逐周期采样，结束当拍就按最新读数重新判线。 */
        /* 选过一次分支后，先确认已经沿单线离开入口。下次遇到
         * 分叉优先走直行出口，避免每绕一圈都重复相同的选路。 */
        if (loop_entered && !loop_exit_armed) {
            /* 离开切点和最短入圆时间分别确认。一旦沿真实单线前行过，
             * 后面一次宽线/急弯不应抹掉这个事实。 */
            uint32_t outer = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), lower_entry_outer);
            uint32_t inner = encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FL), lower_entry_inner);
            if (loop_clear < 30u) {
                if ((!corner || !branch_lock) && single_line && output_left + output_right > 0 &&
                    (!mid_valid || abs_i16(mid_error) <= 100)) loop_clear++;
                else if (loop_clear) loop_clear--; /* 短暂扫到边缘时逐拍扣减单线证据。 */
            }
            if (loop_clear >= 30u && g_control_ticks - lower_entry_tick >= LOWER_EXIT_DELAY_TICKS &&
                (at8236_encoder_frame() == lower_entry_frame ||
                 (inner && outer > inner && outer-inner >= LOWER_EXIT_ARC_COUNTS) ||
                 encoder_step((uint32_t)at8236_encoder_total(AT8236_CH_FR), lower_entry_outer) >=
                    (LOWER_RING_RADIUS_MM + AVOID_TRACK_MM/2u) * 5u *
                    ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q ||
                 g_car.odom.distance_mm - lower_entry_mm >=
                    (LOWER_RING_RADIUS_MM - AVOID_TRACK_MM / 2u) * 5u)) {
                loop_exit_armed = 1;
                ring_event = "RING ARM  ";
            }
        }
        /* 已确认单侧支线后，换向斜坡期间扫过横线不能马上撤销转向。
         * 最长保护窗口结束后，横跨两端的路口仍可按正常规则接管。 */
        committing = corner && branch_lock &&
            (g_control_ticks - corner_since) * CONTROL_PERIOD_MS < BRANCH_GUARD_MS;
        /* 斜入十字可能先看到单侧支线。两端持续同时压线时允许纠正
         * 先前的入弯判断，单拍扫过两端仍受入弯保护。 */
        /* 主循环逐拍消费滤波结果。同一分叉持续见黑、短白或闪烁均不能数两次。 */
        if (route == LOWER_OUT && loop_exit_armed && !rejoining) {
            if (fork_phase == CLEAR_REAR_FORK) {
                if (single_line && !split_left && (physical_mask & 14u) && !(physical_mask & 17u)) {
                    if (physical_mask & 2u) rear_arc_seen = 1;
                    if (fork_clear_ticks < ARC_CENTER_TICKS) fork_clear_ticks++;
                    /* 可能沿后方直线连续读到中央；还应看到左弧或实走半个探头排距。 */
                    if (fork_clear_ticks >= ARC_CENTER_TICKS && (rear_arc_seen ||
                        g_car.odom.distance_mm - rear_fork_mm >= SENSOR_ROW_GAP_MM / 2u))
                        fork_phase = WAIT_FRONT_FORK;
                } else { fork_clear_ticks = 0; rear_arc_seen = 0; }
            } else if (ring_fork_seen(&exit_fork_votes, split_left, physical_mask)) {
                exit_fork_votes = 0;
                if (fork_phase == WAIT_REAR_FORK) {
                    fork_phase = CLEAR_REAR_FORK;
                    fork_clear_ticks = 0;
                    rear_arc_seen = 0;
                    rear_fork_mm = g_car.odom.distance_mm;
                } else exit_fork_seen = 1;
            }
        } else {
            exit_fork_votes = fork_clear_ticks = 0;
            if (route != LOWER_OUT || !loop_exit_armed) fork_phase = WAIT_REAR_FORK;
        }
        junction = !rejoining && !leaving_loop && (route == LOWER_OUT || crossing_armed) && route != FINISH_BLOCK && route != LOWER_IN &&
            route != LOWER_FIRST && route != LOWER_CLEAR &&
            (route == LOWER_OUT ?
                exit_fork_seen :
                (cross_pattern || (route != START_X && route != RETURN_X &&
                 (groups & (groups - 1u)) && (mask & 0x11u))));
        /* 每次穿越后须走离交点。同一交点上的分簇、短单线、再次全黑
         * 可能连续出现；这些变化不能替代到下一个路口的行程。 */
        if (route == UPPER_IN && !crossing && !connector_line_seen) {
            if (single_line && (physical_mask & 4u) && !(physical_mask & 17u) &&
                output_left > 0 && output_right > 0) {
                if (++connector_line_ticks >= 10u) connector_line_seen = 1;
            } else connector_line_ticks = 0;
        }
        /* R5 只等待入口，R6 走离入口后才等待出口。左右次序不决定方向。 */
        if (route == UPPER_IN || route == UPPER_OUT || loop_tail) {
            uint8_t allow = !crossing && !leaving_loop && !rejoining &&
                crossing_armed && !obstacle_nearby &&
                (route == UPPER_OUT || loop_tail || connector_line_seen);
            junction = 0;
            if (!allow) x_enabled = 0;
            else if (!x_enabled) {
                consumed_x = x_events;
                x_enabled = route == UPPER_IN ? X_ENTRY : X_EXIT;
            } else if (consumed_x != x_events) {
                diagonal_cross = 1;
                x_enabled = 0;
            }
        } else x_enabled = 0;
        /* R6 lasts at most one second. A timer is not proof of an X:
         * keep tracking the current curve instead of forcing straight wheels. */
        if (route == UPPER_OUT && !diagonal_cross &&
            (g_control_ticks - crossing_start) * CONTROL_PERIOD_MS >= 1000u) {
            route = RETURN_X;
            loop_tail = 1;
            ring_event = "R7 SEEK   ";
            junction = junction_votes = 0;
            crossing = leaving_loop = exit_guard = 0;
            crossing_armed = 1;
            departed_ticks = sweep_bits = clear_count = 0;
            junction_origin_mm = g_car.odom.distance_mm;
        }
        if (route == RETURN_X && !return_ready)
            junction = 0;
        /* 下方十字仍允许最近五拍三次见线，环岛使用独立的出口判断。 */
        junction_votes = (uint8_t)(((junction_votes << 1) | junction) & 31u);
        target = junction_votes & (junction_votes - 1u);
        if (diagonal_cross ||
            (route == START_X && center_to_black && !rejoining && !crossing && crossing_armed) ||
            (transverse && !rejoining && route == RETURN_X && !crossing) ||
            (junction && (route == LOWER_OUT || (target & (target - 1u))))) {
            junction_votes = 0;
            if (route == START_X) route = LOWER_FIRST;
            else if (route == LOWER_OUT) route = UPPER_IN;
            /* A late X is still the upper loop exit, never the finish crossing. */
            else if (loop_tail) loop_tail = 0;
            else route++;
            departed_ticks = sweep_bits = 0;
            if (route == FINISH_BLOCK) {
                missing = 0;
                goto publish_wheels;
            }
            junction_origin_mm = g_car.odom.distance_mm;
            if (route == UPPER_OUT) {
                bend_trim = 0;
                ring_event = "R6 LOOP   ";
            }
            if (route == RETURN_X) {
                ring_event = "R7 RETURN ";
            }
            if (route == UPPER_IN) {
                exit_last_offset = 0; exit_line_tick = g_control_ticks;
                exit_front_blank_ticks = 0;
                exit_seek_ticks = exit_seek_center = 0;
                /* 判定切点的这一拍也立即切换到三路视野。 */
                physical_mask &= 0x0Eu;
                mask = physical_mask;
                single_line = mask == 2u || mask == 4u || mask == 6u || mask == 8u || mask == 12u;
                sensor_select(&g_car.sensor, mask);
                ring_event = "RING OUT  ";
                last_exit_fork_mm = connector_start = connector_motion_mm = g_car.odom.distance_mm;
                connector_motion_tick = g_control_ticks;
                connector_line_seen = connector_line_ticks = 0;
                exit_side_ticks = 0; exit_side = 0; lower_exit_steer = 0;
                exit_heading_side = exit_heading_votes = 0;
            }
            loop_entered = loop_clear = loop_exit_armed = 0;
            crossing = 1;
            crossing_armed = 0;
            crossing_start = g_control_ticks;
            entry_centered = 0;
            crossed_straight_ticks = 0;
            clear_count = 0;
            corner = 0;
            corner_count = 0;
            missing = 0;
            found_count = 0;
            wide = 0;
            exit_guard = 0;
            curve_memory = arc_steer = last_steer = 0;
            direction = 0;
            pid_reset_state(&g_car.pid);
        }
        if (crossing) {
            elapsed = (g_control_ticks - crossing_start) * CONTROL_PERIOD_MS;
            /* 从急转切进十字时，轮速斜坡可能仍在反转内轮。
             * 两侧命令都向前、且差值收小时才开始计算有效直行时间。 */
            if (output_left > 0 && output_right > 0 && abs_i16(output_left - output_right) <= 20) {
                if (crossed_straight_ticks < CROSS_FORWARD_MS / CONTROL_PERIOD_MS) crossed_straight_ticks++;
            } else crossed_straight_ticks = 0;
            if (crossed_straight_ticks >= CROSS_FORWARD_MS / CONTROL_PERIOD_MS &&
                (mask & 0x04u) && !(mask & 0x11u)) ++clear_count;
            else clear_count = 0;
            /* 连续看到出口再解锁；无明确出口也只有限时直行。 */
            /* 入口防止追随支线。出口一旦前排恢复窄线，立即交回五路纠偏。 */
            if (route == UPPER_OUT) {
                if (elapsed >= 50u && single_line && (mask & 14u) &&
                    !(physical_mask & 17u) && !(front_sample_now & 17u)) entry_centered++;
                else entry_centered = 0;
            }
            if ((route == RETURN_X ? (single_line && physical_mask == front_sample_now) :
                 route == UPPER_OUT ? entry_centered >= 3u : clear_count >= 3u) ||
                (route == UPPER_OUT && elapsed >= 60u && single_line &&
                 (physical_mask == 2u || physical_mask == 8u) && physical_mask == front_sample_now) ||
                elapsed >= (route == UPPER_OUT ? 140u : route == RETURN_X ? 100u : CROSS_FORWARD_MAX_MS)) {
                crossing = 0;
                clear_count = 0;
                exit_guard = route != UPPER_OUT && route != RETURN_X;
                exit_tick = g_control_ticks;
                if (route == UPPER_IN) {
                    leaving_loop = 1;
                    exit_last_offset = 0;
                    exit_line_tick = g_control_ticks;
                    exit_centered = 0;
                    exit_front_centered = 0;
                }
            }
        }
        if (crossing && route == UPPER_IN && physical_mask && !single_line)
            last_exit_fork_mm = g_car.odom.distance_mm;
        if (leaving_loop) {
            /* 前排单线回中且中排也压住中间，持续确认后才重新开放选路。
             * 两排都没有可信位置时缩短盲行，由原丢线保护接手。 */
            uint8_t aligned = single_line && (mask & 4u) && mid_valid && abs_i16(mid_error) <= 50;
            uint8_t release;
            /* 两排相隔120mm。已走离切点且前排只有中央见线时，
             * 允许中排全白的探头间隙；全黑或明确偏向一侧不能代替回中。 */
            if (route == UPPER_IN && sampled_mask == 4u && mid_mask == 0u &&
                g_car.odom.distance_mm - last_exit_fork_mm >= SENSOR_ROW_GAP_MM)
                aligned = 1;
            if (aligned) {
                if (exit_centered < 200u) exit_centered++;
            } else exit_centered = 0;
            /* 看原始五位，避免屏蔽外路后把分叉当单线。中排落后120mm，
             * 偏在探头间隙时也允许前排独立完成接管。 */
            if ((sampled_mask == 4u || sampled_mask == 6u || sampled_mask == 12u) &&
                !exit_seek_ticks && output_left > 0 && output_right > 0) {
                if (exit_front_centered < 100u) exit_front_centered++;
            } else exit_front_centered = 0;
            /* 每次重新看到切点，从这里重新量车身离开分叉的距离。
             * 单纯时间到了不能把分叉交给普通急弯控制。 */
            if (physical_mask && !single_line) last_exit_fork_mm = g_car.odom.distance_mm;
            if (g_car.odom.distance_mm != connector_motion_mm) {
                connector_motion_mm = g_car.odom.distance_mm;
                connector_motion_tick = g_control_ticks;
            }
            release = exit_centered >= (mid_valid ? 10u : 25u) &&
                (g_car.odom.distance_mm - last_exit_fork_mm >= SENSOR_ROW_GAP_MM ||
                 (mid_valid && exit_centered >= 100u &&
                  g_control_ticks - connector_motion_tick >= 1000u / CONTROL_PERIOD_MS));
            if (exit_front_centered >= 100u ||
                (exit_front_centered >= 25u &&
                 g_car.odom.distance_mm - last_exit_fork_mm >= SENSOR_ROW_GAP_MM))
                release = 1;
            /* 丢线由下方连续空白计时统一处理，出岛耗时与丢线时长分别计算。 */
            if (release) {
                if (route == UPPER_IN) {
                    arc_steer = curve_memory = last_steer = 0;
                    ring_event = "LINE OK   ";
                    crossing_armed = 1;
                    filter_old_entry = 1;
                    handoff_mm = g_car.odom.distance_mm;
                    handoff_tick = g_control_ticks;
                    straight_votes = 0;
                    speed_ticks = exit_centered < ARC_CENTER_TICKS ? exit_centered : ARC_CENTER_TICKS;
                    pid_reset_state(&g_car.pid);
                }
                leaving_loop = 0;
                exit_guard = 0;
            }
        }
        if (!crossing && !leaving_loop && !crossing_armed) {
            /* 上环入口和出口共用同一个X。刚穿过时中央可能在黑区内
             * 短暂露出，要沿单线向前走一段才允许再计这个交点。 */
            if (route == UPPER_OUT) {
                /* 小圈急弯时内轮会反转。连续看见普通窄线即可累计离口证据；
                 * 短暂漏线逐拍扣减，累计离开入口后才接受反向序列。 */
                if (single_line && (output_left > 0 || output_right > 0)) {
                    if (clear_count < 40u) clear_count++;
                    if (clear_count >= 40u ||
                        (clear_count >= 12u && g_car.odom.distance_mm-junction_origin_mm >= 200u))
                        crossing_armed = 1;
                } else if (clear_count) clear_count--;
            } else if (single_line && output_left > 0 && output_right > 0 && !(mask & 0x11u)) {
                if (++clear_count >= 8u) crossing_armed = 1;
            } else clear_count = 0;
        }
        if (route == UPPER_IN && (crossing || leaving_loop)) {
            /* 下圆切点已确认。中央和左圆弧同时入眼时中央优先；
             * 左一、左二孤立出现不能用来更新出口方向记忆。 */
            int16_t offset = 0;
            int8_t side = single_line && !(physical_mask & 4u) ?
                          ((physical_mask & 3u) ? -1 : 1) : 0;
            /* 一闪而过的侧支不改变方向。连续偏在同侧或两排一致时，
             * 出口线本身已偏向车侧，需要跟回来；左右对称处理。 */
            uint8_t paired = physical_mask == 12u;
            /* 切点处前排已到出口，中排还落后120mm，可能仍在旧圆弧上。
             * 编码器停更时最多保护1秒；期间允许右二轻修，避免向左追旧弧。 */
            tangent_guard = g_car.odom.distance_mm - connector_start < SENSOR_ROW_GAP_MM &&
                (g_control_ticks - crossing_start) * CONTROL_PERIOD_MS < 1000u;
            if (paired) {
                /* 中央和相邻内探头同亮是一簇偏心的线。完全拉直会错过第一拍偏移。 */
                exit_side = physical_mask == 6u ? -1 : 1;
                exit_side_ticks = 2u;
                offset = exit_side * 50;
                exit_last_offset = offset;
                exit_line_tick = g_control_ticks;
            } else if (side) {
                if (side != exit_side) {
                    exit_side_ticks = 0;
                    exit_last_offset = 0; /* 换侧待确认期间，短白不能恢复旧侧转向。 */
                }
                exit_side = side;
                if (exit_side_ticks < 20u) exit_side_ticks++;
                /* 左二可能仍压着旧圆弧。只有中排也持续偏左才采纳左转。 */
                if ((side > 0 || (!tangent_guard && mid_valid && mid_error <= -75)) &&
                    (exit_side_ticks >= 8u ||
                    (exit_side_ticks >= 3u && exit_last_offset * side > 0) ||
                    (exit_side_ticks >= 3u && mid_valid && side * mid_error >= 75))) {
                    offset = g_car.sensor.error;
                    exit_last_offset = offset;
                    exit_line_tick = g_control_ticks;
                }
            } else {
                exit_side_ticks = 0;
                if (physical_mask & 4u) {
                    exit_last_offset = 0;
                    exit_line_tick = g_control_ticks;
                } else if (!physical_mask && mid_valid && abs_i16(mid_error) <= 50)
                    offset = 0;
                else if (!physical_mask &&
                           (g_control_ticks - exit_line_tick) * CONTROL_PERIOD_MS <= 120u)
                    offset = exit_last_offset;
            }
            /* 切点处探头可能从最外路直接跳到中央。限制转向幅度和
             * 每拍增量；居中或分簇时快速卸掉差速，避免惯性带过直线。 */
            {
                /* 持续偏到单独内路才加强转向；回中附近保持原增益。 */
                int16_t wanted = STEER_SIGN * offset / (abs_i16(offset) >= 100 ? 4 : 6);
                int16_t step = offset ? 4 : 8;
                /* 前排选出口，中排校正车身朝向。中央压线但底盘偏斜时，
                 * 使用前后偏差之差；孤立右外线和分簇期间不采纳此修正。 */
                int8_t heading_side = 0;
                if (!tangent_guard && mid_valid && single_line && physical_mask != 6u &&
                    (physical_mask != 2u || offset < 0) && (physical_mask & 14u) &&
                    abs_i16(offset - mid_error) > 50) {
                    int16_t heading = STEER_SIGN * (offset - mid_error) / 5;
                    heading_side = heading > 0 ? 1 : -1;
                    if (exit_heading_side != heading_side) exit_heading_votes = 0;
                    if (exit_heading_votes < 5u) exit_heading_votes++;
                    if (heading > 24) heading = 24;
                    if (heading < -24) heading = -24;
                    if (exit_heading_votes >= 5u) wanted += heading;
                } else exit_heading_votes = 0;
                exit_heading_side = heading_side;
                if (abs_i16(offset) >= 100) {
                    if (wanted > 36) wanted = 36;
                    if (wanted < -36) wanted = -36;
                } else {
                    if (wanted > 26) wanted = 26;
                    if (wanted < -26) wanted = -26;
                }
                if (wanted > lower_exit_steer + step) lower_exit_steer += step;
                else if (wanted < lower_exit_steer - step) lower_exit_steer -= step;
                else lower_exit_steer = wanted;
                steer = lower_exit_steer;
            }
            direct_steer = 1;
            base = crossing ? LOOP_ALIGN_SPEED : BASE_SPEED_ALIGN;
            /* 双排连续对正即可边验证离开切点边提速。 */
            if (leaving_loop && exit_centered && !obstacle_nearby)
                base += (exit_centered < 20u ? exit_centered : 20u) * 4;
            /* 离线后继续等速前推会越走越远。先以小前进量沿最近确认的
             * 偏移纠正；连续无前排反馈后交还给正常丢线回扫。 */
            if (!physical_mask && !exit_seek_ticks) {
                base = ARC_INNER_MIN / 2;
                if (exit_front_blank_ticks < 255u) exit_front_blank_ticks++;
                /* 中排仍居中时允许前排短暂跨过探头间隙，最长420ms。 */
                if (exit_front_blank_ticks * CONTROL_PERIOD_MS >=
                    (mid_valid && abs_i16(mid_error) <= 50 ? 420u : 180u)) {
                    /* 切点后仍是直线。普通丢线回扫可能按入环方向左转，
                     * 因此继续由出口控制两轮，给车头一次有限的接线机会。 */
                    ring_event = "EXIT SEEK ";
                    exit_seek_ticks = 1;
                    exit_seek_center = 0;
                    gap_memory_valid = 0;
                }
            } else exit_front_blank_ticks = 0;
            if (exit_seek_ticks) {
                /* 两侧旧圆弧不能重启计时。缓慢沿切线推进，只有明确的
                 * 右二单线才小幅向右修正，中央重新见线即收回差速。 */
                base = ARC_INNER_MIN;
                steer = physical_mask == 8u ? STEER_SIGN * 12 : 0;
                lower_exit_steer = steer;
                exit_last_offset = 0;
                if (single_line && (physical_mask & 4u)) exit_seek_center++;
                else exit_seek_center = 0;
                if (exit_seek_center >= 3u) {
                    exit_seek_ticks = exit_front_blank_ticks = 0;
                    exit_line_tick = g_control_ticks;
                    ring_event = "RING OUT  ";
                } else if (++exit_seek_ticks > 700u / CONTROL_PERIOD_MS) {
                    fault = 1; /* 未接回中央，停车，不把旧左弧交给普通急转。 */
                }
            }
        } else if (crossing) {
            if (route == UPPER_OUT || route == RETURN_X) {
                /* X 口先消除旧转向，再保持等速。分开控制前进量和轮差，
                 * 避免下发从高速突然掉到低速、下一拍又突然加速的轮令。 */
                output_left = approach_command(previous_left, SMALL_LOOP_SPEED, 30, 30);
                output_right = approach_command(previous_right, SMALL_LOOP_SPEED, 30, 30);
                base = (output_left + output_right) / 2;
                steer = (output_right - output_left) / 2;
                gap_memory_valid = straight_votes = 0;
                goto publish_wheels;
            }
            base = route == LOWER_FIRST ? pass_speed : LOOP_ALIGN_SPEED;
            steer = 0;
            if (elapsed >= CROSS_FORWARD_MS && single_line && !(mask & 4u)) {
                direct_steer=1;
                steer=STEER_SIGN*g_car.sensor.error/3;
            }
            steer *= 2; /* 路口转向加倍，直穿时零差速仍为零。 */
            /* 前排穿过横线时保持两侧等速目标，出口确认后恢复航向修正。 */
            /* 保留真实上一拍的轮速，由输出斜坡逐步收掉差速。 */
        } else if (route == RETURN_X && !loop_tail && !physical_mask && mid_valid &&
                   (g_control_ticks-crossing_start)*CONTROL_PERIOD_MS < 850u) {
            /* Only bridge a front gap with the middle row. It cannot
             * confirm an exit or override a visible front stripe. */
            steer = STEER_SIGN * mid_error / 2;
            base = SMALL_LOOP_SPEED;
            direct_steer = 1;
            gap_memory_valid = 0;
        } else {
        /* 近直角证据：最外探头有效，对侧最外探头无效。
         * 允许B同时有效，防止B+外侧组合被最近位置算法忽略。
         * 连续确认后锁定，普通A/C修正不进入原地转向。 */
        candidate = ((g_car.sensor.raw & 0x01u) && !(g_car.sensor.raw & 0x10u)) ? -1 :
                    ((g_car.sensor.raw & 0x10u) && !(g_car.sensor.raw & 0x01u)) ? 1 : 0;
        /* 进入宽黑区时一次性清掉旧转向；出去后的短窗口优先接中心线。 */
        if (!committing && g_car.sensor.active >= 4u && !fork) {
            if (!wide) {
                arc_steer = 0;
                last_steer = 0;
                direction = 0;
                pid_reset_state(&g_car.pid);
            }
            exit_guard = 1;
            exit_tick = g_control_ticks;
            wide = 1;
            wide_clear = 0;
        } else if (wide) {
            /* 4/5路黑之间的短暂跳变不重新触发左右急转。 */
            if (++wide_clear >= 3u) wide = 0;
        }
        if ((g_control_ticks - exit_tick) * CONTROL_PERIOD_MS >= 180u)
            exit_guard = 0;
        /* 下圆从直线左侧分出；相切时支线可能只扫到左内探头，
         * 尚未碰到最左探头。只在已通过起点十字后的指定路段使用。 */
        /* 第二个分叉允许探头间隙造成的短时漏读：最近五拍至少三拍
         * 符合双线特征，且当前仍可见左支，才实际锁定。 */
        inner_entry = 0;
        if (route == LOWER_IN && crossing_armed && !exit_guard && !wide)
            inner_entry = ring_fork_seen(&entry_votes, split_left, physical_mask);
        else entry_votes = 0;
        if (route == LOWER_IN) candidate = inner_entry ? -1 : 0;
        follow_center = exit_guard && (g_car.sensor.raw & 0x04u) &&
                        g_car.sensor.active < 4u;
        if (follow_center || wide || (!crossing_armed && exit_guard))
            candidate = 0;
        /* 上环是X形交点，沿车头方向穿过即可进环/出环；禁止在这里
         * 把中央与单侧外探头的组合锁成原地旋转。 */
        on_loop = route == LOWER_OUT;
        if (!on_loop || missing || corner || wide) curve_memory = 0;
        /* 环内分支不能另锁一个入弯方向；持续的单簇外沿误差在下方单独处理。 */
        if (on_loop || (fork && route != LOWER_IN)) candidate = 0;
        if (route == LOWER_FIRST || route == LOWER_CLEAR) candidate = 0;
        if (fork && route == LOWER_IN && candidate > 0) candidate = 0;
        /* 分叉按路线选；单簇黑线持续落在最外沿则是位置误差。
         * 环内也要允许找回中央。用原始滤波位图，避免把选线后的
         * 分叉残片误判为真正的单线外沿。 */
        /* 下圆两个切点之间仍走普通差速纠偏，但不锁原地急转；
         * 否则外探头先压线会占住 corner，随后成立的入口投票无法接管。 */
        if (route != LOWER_FIRST && route != LOWER_CLEAR && route != LOWER_IN &&
            crossing_armed && !exit_guard && single_line && mask) {
            if (physical_mask == 1u || physical_mask == 3u) candidate = -1;
            if (physical_mask == 16u || physical_mask == 24u) candidate = 1;
        }
        /* 前排选择支路；中排全黑不能否决前排已确认的急转方向。 */
        if (rejoining) candidate = 0; /* 交接时先用普通差速把前排收回中央。 */
        if (!corner) {
            if (candidate && candidate == corner_candidate) {
                if (corner_count < ARC_OUTER_TICKS) corner_count++;
            } else { corner_candidate = candidate; corner_count = candidate ? 1u : 0u; }
            /* B与外沿同时看到支线时保留快速选路；单侧外沿先沿弧追线。 */
            if (corner_count >= (inner_entry ? 1u : (fork ? 3u : (!on_loop && route!=LOWER_IN && single_line && (physical_mask==1u || physical_mask==16u) ? 3u : ARC_OUTER_TICKS)))) {
                corner = candidate;
                branch_lock = fork || inner_entry;
                branch_turn_ticks = 0;
                if (branch_lock && route == LOWER_IN) {
                    ring_event = "RING IN   ";
                    lower_entry_tick = g_control_ticks;
                    lower_entry_mm = g_car.odom.distance_mm;
                    lower_entry_inner = (uint32_t)at8236_encoder_total(AT8236_CH_FL);
                    lower_entry_outer = (uint32_t)at8236_encoder_total(AT8236_CH_FR);
                    /* 记下入圆瞬间两前轮计数，之后只用它们的差值判断转角。 */
                    lower_entry_frame = at8236_encoder_frame();

                    route = LOWER_OUT;
                    loop_entered = 1;
                    loop_exit_armed = loop_clear = 0;
                }
                left_old_line = 0;
                direction = candidate;
                corner_since = g_control_ticks; turn_white_ticks = 0;
                inner_votes = 0;
                inner_side = 0;
                corner_center = 0;
                /* 保留实际上一轮输出，由末端斜率限制逐渐转入旋转。
                 * 清零软件历史不会立刻停住电机，反而使下一条命令突跳。 */
            }
        }
        /* 全黑优先进入宽区通过，避免沿用旧急转计时而误触发停车。
         * 保留last_steer作为入口方向；离开宽区后重新根据探头纠偏。 */
        if (wide) {
            corner = 0;
            corner_count = 0;
            corner_candidate = 0;
            missing = 0;
            found_count = 0;
        }
        /* 普通直角和小圈后的返程弯单独控制。分叉、环岛和避障沿用原策略。 */
        road_curve = !branch_lock && !on_loop && !loop_tail && !fork &&
            !obstacle_nearby && !rejoining && !filter_old_entry &&
            (route == START_X || route == UPPER_IN || route == RETURN_X);
        if (corner) {
            if (!physical_mask) turn_white_ticks++; else turn_white_ticks = 0;
            if (!(g_car.sensor.raw & 0x04u)) left_old_line = 1;
            /* 转动至少100ms后，B稳定且外侧释放即可回到循迹。
             * 不再要求B曾完全离线，避免连续弯道B一直有效时无法退出。 */
            /* 等斜坡输出建立朝向圆内的差速后才累计确认时间。 */
            if (branch_lock && corner * (output_left - output_right) >= BASE_SPEED_ALIGN * (int)AVOID_TRACK_MM / LOWER_RING_RADIUS_MM - 8) {
                if (branch_turn_ticks < BRANCH_TURN_TICKS) branch_turn_ticks++;
            } else branch_turn_ticks = 0;
            /* 切点的中排居中也可能是原直线。至少走完一段左弧，再用
             * 中央探头离线后重获线、或入口双探头收窄到单中央来确认。 */
            if ((!branch_lock || ((left_old_line || mask == 0x04u) &&
                 branch_turn_ticks >= BRANCH_TURN_TICKS &&
                 (g_control_ticks - corner_since) >= LOWER_COMMIT_TICKS)) &&
                (g_control_ticks - corner_since) * CONTROL_PERIOD_MS >= 100u &&
                (g_car.sensor.raw & 0x04u) && !(g_car.sensor.raw & 0x11u) &&
                (!road_curve || physical_mask == 4u)) {
                if (corner_center < TURN_CENTER_CONFIRM) corner_center++;
            } else corner_center = 0;
            /* 黑线在内探头与中央之间时，中央可能一直不亮。使用未经选支的
             * 前排位图，同侧内探头近几拍反复见线即可交回连续差速循迹。 */
            if (physical_mask == 2u || physical_mask == 8u) {
                int8_t side = physical_mask == 2u ? -1 : 1;
                if (inner_side != side) inner_votes = 0;
                inner_side = side;
                if (inner_votes < 8u) inner_votes += 2u;
            } else if (!physical_mask && inner_votes) inner_votes--;
            else inner_votes = 0;
            if (corner_center >= TURN_CENTER_CONFIRM ||
                ((!road_curve || inner_side != corner) && inner_votes >= 6u && (physical_mask == 2u || physical_mask == 8u) &&
                 (g_control_ticks - corner_since) >=
                    (branch_lock ? LOWER_COMMIT_TICKS : 150u / CONTROL_PERIOD_MS) &&
                 (!branch_lock || (left_old_line && inner_side == corner)))) {
                corner = 0;
                corner_count = 0;
                missing = 0;
                wide = 0;
                found_count = 0;
                /* 下圆入口交接时仍在弧上，应让下一拍继续随左线纠偏。 */
                exit_guard = !branch_lock;
                exit_tick = g_control_ticks;
                if (!on_loop && !branch_lock) { speed_ticks = 0; straight_votes = 0; }
                arc_steer = branch_lock ? (output_right - output_left) / 2 : 0;
                last_steer = (int16_t)((int32_t)arc_steer * 256 / AXLE_STEER_GAIN_Q8);
                pid_reset_state(&g_car.pid);
            } else if (turn_white_ticks >= 2000u / CONTROL_PERIOD_MS || (g_control_ticks - corner_since) >= TURN_TIMEOUT_TICKS) {
                fault = 2; /* 急转超时，不是终点 */
            }
        }
        if (corner) {
            base = 0; /* 左右等幅反向，避免向前分量削弱内侧反转命令。 */
            steer = (int16_t)(-corner * PIVOT_TURN_SPEED);
            /* 下圆与主线相切，先让两侧轮都向前滚入弧线。若探头一直
             * 未确认回线，再交给原来的限幅旋转及超时保护。 */
            if (!branch_lock) {
                /* 普通弯优先滚动转向，最外侧持续压线才需要原地转向。 */
                if (road_curve && single_line && (physical_mask & 14u) && !(physical_mask & 17u)) {
                    /* 轮距150、半径150时，理想半轮差为基速的一半。
                     * 内侧仍偏线时补偿，双探头过渡时收小，回中后逐拍卸力。 */
                    base = CONNECTOR_CURVE_SPEED;
                    direct_steer = 1;
                    if (physical_mask == 4u) {
                        int16_t arc = (int16_t)(base * (int)AVOID_TRACK_MM / (2 * CORNER_RADIUS_MM));
                        /* 只延续已经形成的转向。黑线移到另一侧时立即交还探头。 */
                        steer = -corner * arc * ((int)TURN_CENTER_CONFIRM - corner_center) / (int)TURN_CENTER_CONFIRM;
                    }
                    else {
                        steer = (int16_t)(base * (int)AVOID_TRACK_MM / (2 * CORNER_RADIUS_MM));
                        if (!(physical_mask & 4u)) steer += steer / 2;
                        /* 普通弯增加25%轮差，保留内轮前进量，避免靠锁死内轮拐弯。 */
                        rolling_corner = 1;
                        steer = steer * ROAD_DIFF_PERCENT / 100;
                        if (steer > base - 40) base = steer + 40;
                        if (physical_mask & 8u) steer = -steer;
                    }
                } else if ((mask & 4u) && !(mask & 17u)) { base=ARC_INNER_MIN; steer=0; }
                else if (!on_loop && single_line && abs_i16(g_car.sensor.error)==100) {
                    base = route == UPPER_IN && !obstacle_nearby && !rejoining ? CONNECTOR_CURVE_SPEED : BASE_SPEED_ALIGN; direct_steer=1;
                    steer=(int16_t)((g_car.sensor.error<0?1:-1)*base*(int)AVOID_TRACK_MM*3/(4*CORNER_RADIUS_MM));
                }
                else if (single_line && g_car.sensor.error != 0) {
                    corner = g_car.sensor.error < 0 ? -1 : 1;
                    direction = corner;
                    steer = -corner * (abs_i16(g_car.sensor.error) <= 100 ?
                                      CENTER_APPROACH_STEER : (on_loop ? PIVOT_TURN_SPEED : 92));
                }
            } else if (g_control_ticks - corner_since < LOWER_ROLL_TICKS) {
                base = BASE_SPEED_ALIGN;
                direct_steer=1;
                steer = -corner * LOWER_ENTRY_HALF_DIFF; /* 基速130时，内外轮目标80和180。 */
            }
            /* 长时间全白可能已扫过黑线，在原有两秒时限内回扫一次。 */
            if (!physical_mask && turn_white_ticks >=
                1650u / CONTROL_PERIOD_MS) {
                base = 0;
                steer = corner * CENTER_APPROACH_STEER;
            }
            last_steer = steer;
        } else {
        /* 宽黑区有线但位置不明确，不能当作全白丢线去旋转搜索。 */
        if (g_car.sensor.lost) {
            if (!missing) {
                missing = 1;
                missing_since = g_control_ticks;
            }
            found_count = 0;
        } else if (missing) {
            if (++found_count >= TURN_CENTER_CONFIRM) {
                missing = 0;
                found_count = 0;
                pid_reset_state(&g_car.pid);
                /* 回线不清零轮速；下面的斜率限制平滑接回巡航。 */
            }
        }

        if (missing) {
            elapsed = (g_control_ticks - missing_since) * CONTROL_PERIOD_MS;
            if (elapsed >= LINE_LOST_TIMEOUT_MS) fault = 1;
            if (!g_car.sensor.lost) {
                /* 重获线的第一拍就使用新方向，确认期间低速，不继续沿旧方向旋转。 */
                base = ARC_INNER_MIN;
                steer = (int16_t)(STEER_SIGN * g_car.sensor.error / 10);
            } else if (on_loop && elapsed < 240u) {
                /* 先收前进量，保留前排最后一次有效偏差的方向。回线确认
                 * 期间根据新误差减小转向，避免刚扫到黑线又转过去。 */
                int16_t side = direction;
                if (!side) side = route == LOWER_OUT ? -1 : 1;
                base = ARC_INNER_MIN;
                steer = (int16_t)(-side * 10);
            } else if (elapsed < 100u) {
                /* 短于100ms的探头间隙保持当前轮速，避免每次漏检都减速再加速。 */
                hold_output = 1;
                base = (int16_t)((output_left + output_right) / 2);
                steer = (int16_t)((output_right - output_left) / 2);
            } else if (elapsed < 300u) {
                base = LOST_SEARCH_SPEED / 2;
                steer = direction ? (int16_t)(-direction * TRACK_STEER_LIMIT) : last_steer;
            } else {
                base = 0;
                /* 有方向记忆则保持；无方向时有限时左右扫描，不声称知道线在哪。 */
                steer = direction ? (int16_t)(-direction * PIVOT_TURN_SPEED) :
                    (int16_t)((((elapsed - 300u) / 400u) & 1u) ?
                              -PIVOT_TURN_SPEED : PIVOT_TURN_SPEED);
            }
        } else if (wide) {
            /* 沿进入宽区之前的转向低速通过；不强制直走，也不积累PID。 */
            base = BASE_SPEED_CURVE;
            steer = last_steer;
            /* 宽区只缓慢向前走弧线，不在缺少位置证据时原地打圈。 */
            /* 后面还会放大差速。限制最终差速，保证宽区两侧均向前。 */
            target = (int16_t)((int32_t)base * 128 / AXLE_STEER_GAIN_Q8);
            if (steer > target) steer = target;
            if (steer < -target) steer = -target;
        } else {
            magnitude = inner_speed ? 0 : abs_i16(g_car.sensor.error);
            /* 两个相邻内探头常同时压住直线；中排居中时允许平稳恢复基础速度。 */
            if (!on_loop && !fork && mid_valid && abs_i16(mid_error) <= 50 &&
                (physical_mask == 6u || physical_mask == 12u)) magnitude = 0;
            if (magnitude > 200) magnitude = 200;
            /* 误差越大前进越慢，但外探头有线时仍走弧线，不立即反转。 */
            /* 下圆出环后至上环之间有一段长直道。先确认编码器已有
             * 行程；用距离和时间双重限制，避免整段都以高速度接近上环。 */
            cruise_allowed = (route == UPPER_IN && g_car.odom.distance_mm - connector_start >= 30u &&
                           connector_line_seen &&
                           (g_car.odom.distance_mm - connector_start < CONNECTOR_FAST_MM || physical_mask == 4u) &&
                           (g_control_ticks - connector_motion_tick) * CONTROL_PERIOD_MS < 5000u) &&
                          (inner_speed || mask == 4u || mask == 6u || mask == 12u) &&
                          !exit_guard && !obstacle_nearby;
            /* 两排均有单线依据且入口动作已经完成，才给滚动跟弧提速。 */
            rolling_loop = on_loop && crossing_armed && loop_exit_armed &&
                           single_line && (physical_mask & 14u) && mid_valid && !fork &&
                           !exit_guard && !obstacle_nearby;
            base = (int16_t)(TRACK_REFERENCE_SPEED -
                (int32_t)(TRACK_REFERENCE_SPEED - BASE_SPEED_CURVE) * magnitude / 200);
            target = (int16_t)(BASE_SPEED_ALIGN +
                (int32_t)(TRACK_REFERENCE_SPEED - BASE_SPEED_ALIGN) * speed_ticks / ARC_CENTER_TICKS);
            if (base > target) base = target;
            if (route == UPPER_IN && connector_line_seen && single_line && !exit_guard &&
                !fork && !rejoining && !obstacle_nearby && base < CONNECTOR_CURVE_SPEED)
                base = CONNECTOR_CURVE_SPEED;
            /* 圆弧即使短暂只亮中央也不能按长直线提速。 */
            if (on_loop && base > BASE_SPEED_ALIGN) base = BASE_SPEED_ALIGN;
            if (rejoining) {
                cruise_allowed = rolling_loop = 0;
                if (base > BASE_SPEED_ALIGN) base = BASE_SPEED_ALIGN;
            }
            /* 前排预判弯道，中排反馈底盘横向位置；只在普通循迹融合。 */
            target = g_car.sensor.error;
            /* 入口中心和单侧外沿同时压线：确认支路期间先轻微对准，
             * 出口则优先中心，避免同一条外沿立即再次锁定急转。 */
            if (follow_center) target = 0;
            else if (candidate && (g_car.sensor.raw & 0x04u))
                target = 50 * candidate;
            /* 小偏差给小差速，大偏差允许更紧的弧线。目标直接使用最终轮速
             * 单位；若先按base限制差速再给两轮补速，外探头压线反而转得更缓。 */
            steer = STEER_SIGN * pid_step(&g_car.pid, target) / 2;
            if (on_loop && !follow_center) {
                curve_memory += STEER_SIGN * target;
                if (curve_memory > LOOP_BIAS_LIMIT * 256) curve_memory = LOOP_BIAS_LIMIT * 256;
                if (curve_memory < -LOOP_BIAS_LIMIT * 256) curve_memory = -LOOP_BIAS_LIMIT * 256;
            } else curve_memory = 0;
            steer += STEER_SIGN * target / 5 + curve_memory / 256;
            if (!rejoining && route != LOWER_FIRST && route != LOWER_CLEAR && route != LOWER_IN &&
                single_line && (physical_mask == 2u || physical_mask == 8u))
                /* 15mm 横向修正、120mm 两排间距，按小角度圆弧估算附加差速。 */
                steer += (physical_mask == 2u ? 1 : -1) *
                         (base * (int)AVOID_TRACK_MM * 15 / (SENSOR_ROW_GAP_MM * SENSOR_ROW_GAP_MM)); /* 左二或右二单独压线时加强纠偏。 */
            /* 普通橡胶轮由同侧前后轮一起转向。两排位置之差近似反映车头
             * 与线的夹角。例如前排居中、中排见左线，车头已朝左，要小幅向右回正。 */
            if (target == 0) steer = curve_memory / 256;
            if (route != LOWER_IN && route != LOWER_CLEAR && route != LOWER_FIRST &&
                middle_usable && single_line && !inner_entry && !exit_guard && !fork) {
                int16_t correction = STEER_SIGN * (target - middle_position) / 6;
                /* 前后两排横向交错半格，中央探头间的小差异不值得来回修正。 */
                if (abs_i16(target - middle_position) <= SENSOR_ERROR_SCALE / 2) correction = 0;
                if (past && mid_valid && middle_position)
                    correction += STEER_SIGN * (past->error - middle_position) / 16;
                if (correction > MID_HEADING_LIMIT) correction = MID_HEADING_LIMIT;
                if (correction < -MID_HEADING_LIMIT) correction = -MID_HEADING_LIMIT;
                steer += correction;
                if (target && steer * (STEER_SIGN * target) < 0) steer = 0;
            }
            magnitude = ((route == LOWER_OUT ? RING_REFERENCE_SPEED : TRACK_REFERENCE_SPEED) - ARC_INNER_MIN) / 2;
            if (!rejoining && !obstacle_nearby && (on_loop || abs_i16(target) >= 150)) {
                steer = steer * (route == LOWER_OUT ? 28 : 25) / 8;
                magnitude = (magnitude + magnitude / 4) * 15 / 8;
            }
            /* 直线附近，中排仍居中时压低前排小偏差的差速，避免来回跨线。 */
            if (!on_loop && !fork && !rejoining && single_line && mid_valid &&
                abs_i16(mid_error) <= 50 && abs_i16(target) <= 100 && !exit_guard &&
                (cruise_allowed || arc_steer * steer < 0) && !g_car.avoid.handoff_guard && !obstacle_nearby)
                steer = steer * 2 / 3;
            if (steer > magnitude) steer = magnitude;
            if (steer < -magnitude) steer = -magnitude;
            /* 同侧连续纠偏时平滑差速；黑线换侧时保持原来的快速响应。 */
            if (arc_steer * steer > 0 && !on_loop && !fork && !rejoining)
                arc_steer = (2 * arc_steer + steer) / 3;
            else arc_steer = (arc_steer + steer) / 2;
            steer = arc_steer;
            direct_steer = 1;
            if (g_car.sensor.error > PID_DEAD_ZONE) direction = 1;
            if (g_car.sensor.error < -PID_DEAD_ZONE) direction = -1;
            last_steer = (int16_t)((int32_t)steer * 256 / AXLE_STEER_GAIN_Q8);
            /* A、AB、C、BC分别表示黑线落在左内侧或右内侧的一组相邻探头。
             * 前排有清晰弧线时才加速；支路线型、出口保护期单独处理。 */
            ordinary_arc = !inner_entry && !exit_guard && !fork && (arc_steer != 0 || g_car.sensor.error != 0);
        }
        }
        }
        if (fault) stop = 1;
    }

    /* 只记清晰窄线对应的实际轮令。全白后短暂沿原曲率通过探头间隙；
     * 状态机仍逐拍运行，近障、终点和故障照常优先接管。 */
    if (physical_mask || stop || state != RUN_LINEFOLLOW || obstacle_nearby) {
        gap_memory_valid = !stop && state == RUN_LINEFOLLOW && !obstacle_nearby &&
                           single_line && !crossing && !leaving_loop && !wide;
        gap_line_tick = g_control_ticks;
    }
    /* 路线状态决定本拍轮令归谁控制。下环出口虽已推进到连接段，
     * 穿线和对正期间仍属环岛。上交点第二次穿越同理。 */
    if (state == RUN_FINISH) zone = ZONE_FINISH;
    else if (route == LOWER_OUT || (route == UPPER_IN && (crossing || leaving_loop)))
        zone = ZONE_RING;
    else if ((crossing && route != LOWER_FIRST) || leaving_loop) zone = ZONE_JUNCTION;
    else if (corner) zone = ZONE_CORNER;
    else zone = ZONE_CRUISE;
    if (zone != previous_zone) {
        straight_votes = 0;
        gap_memory_valid = 0;
        previous_zone = zone;
    }
    /* Only the front X event clears loop_tail, never elapsed time or
     * a centered line. The R6 timer changes the display phase only. */
    small_loop = (route == UPPER_OUT || loop_tail) && state == RUN_LINEFOLLOW &&
                 !crossing && !leaving_loop && !rejoining && !obstacle_nearby &&
                 !hold_output && !missing && physical_mask && !fault;
    cruise_allowed = cruise_allowed && zone == ZONE_CRUISE && !small_loop;
    if (route == LOWER_OUT && physical_mask &&
        ((fork_phase == CLEAR_REAR_FORK && !(physical_mask & 3u)) ||
         ((!single_line || physical_mask == 4u) &&
          (fork_phase == CLEAR_REAR_FORK || ring_noise_hold || (loop_exit_armed && !near_lower_tangent)))) &&
        !stop && !rejoining && !obstacle_nearby) {
        /* 有黑线但方向不明时，按圆弧给出最小轮差。全白交给原有的
         * 短时轮速记忆和丢线保护，不能把刚才的右纠偏强制改成左转。 */
        int16_t arc_trim = BASE_SPEED_ALIGN * AVOID_TRACK_MM / (2u * LOWER_RING_RADIUS_MM);
        base = BASE_SPEED_ALIGN;
        if (!direct_steer || steer < arc_trim) steer = arc_trim;
        direct_steer = 1;
        hold_output = gap_memory_valid = rolling_loop = 0;
    }
    if (stop) {
        straight_votes = 0;
        output_left = 0;
        output_right = 0; /* 停车不使用缓慢减速，保护优先 */
        base = 0;
        steer = 0;
        if (fault || state == RUN_FINISH) signal_led_on();
    } else if (!crossing && !leaving_loop && !physical_mask && gap_memory_valid &&
               (g_control_ticks - gap_line_tick) * CONTROL_PERIOD_MS <= 200u) {
        /* output_left/right 就是上一拍实际发送的轮令。 */
        base = (output_left + output_right) / 2;
        steer = (output_right - output_left) / 2;
    } else {
        /* 先放大差速再平滑，避免单周期变化被驱动层再次放大。 */
        if (!hold_output && !direct_steer)
            steer = (int16_t)((int32_t)steer * AXLE_STEER_GAIN_Q8 / 256);
        /* 差速例子：base=100、steer=20 时，左轮目标 80、右轮 120，车头向左。
         * 两侧都是 100 时直走；
         * base 为 0 时两侧可以反向，让车原地转头。 */
        left = (int16_t)(base - steer);
        right = (int16_t)(base + steer);
        if (hold_output) { left = output_left; right = output_right; }
        /* 同比例缩放，保留左右比例；单独截断会改变弯道曲率。 */
        magnitude = abs_i16(left);
        if (abs_i16(right) > magnitude) magnitude = abs_i16(right);
        target = corner ? CORNER_WHEEL_LIMIT : (missing && !hold_output ? SEARCH_WHEEL_LIMIT : TRACK_SPEED_LIMIT);
        if (direct_steer && !corner && !missing) target = inner_speed && ordinary_arc ? TRACK_SPEED_LIMIT : TRACK_REFERENCE_SPEED;
        switch (zone) {
        case ZONE_RING:
            target = corner ? BRANCH_WHEEL_LIMIT : missing ? SEARCH_WHEEL_LIMIT : RING_REFERENCE_SPEED;
            break;
        case ZONE_JUNCTION:
            target = TRACK_REFERENCE_SPEED + 35;
            break;
        case ZONE_CORNER:
            target = rolling_corner ? 330 : CORNER_WHEEL_LIMIT;
            break;
        default:
            break;
        }

        if (magnitude > target) {
            left = (int16_t)((int32_t)left * target / magnitude);
            right = (int16_t)((int32_t)right * target / magnitude);
        }
        /* 下圆单簇已偏到外探头时允许内轮减速或反转，保住纠偏轮差。 */
        if (ordinary_arc && (zone == ZONE_RING || zone == ZONE_CRUISE) &&
            !(route == LOWER_OUT && single_line && (physical_mask & 17u))) {
            /* 给两侧补相同的前进量，优先保留左右速度差；外轮仍受总限幅。 */
            int16_t low = left < right ? left : right;
            int16_t lift = ARC_INNER_MIN - low;
            /* Tight arcs can use the available outer-wheel headroom. */
            if (zone == ZONE_RING) target = RING_REFERENCE_SPEED;
            /* Upper crossing loop needs the inner wheel to reverse on tight arcs. */

            if (lift > 0) {
                left += lift;
                right += lift;
                if (left > target) left = target;
                if (right > target) right = target;
            }
        }
        if (rolling_loop && zone == ZONE_RING && route == LOWER_OUT && left > 0 && right > 0) {
            /* 两侧同比例增加约17%，保留原弯道半径；原地转向不走此分支。 */
            left += left / 6;
            right += right / 6;
        }
        if (cruise_allowed) {
            const int16_t cruise_ticks = CONNECTOR_FAST_VOTES;
            int16_t boost;
            /* 前排仍沿直线时，中排偶发漏读只逐步撤掉巡航增量。
             * 外沿、近障或路口仍由外层条件直接取消巡航。 */
            /* 中排探头之间正好漏线时，稳定的前排中央单线也能确认直道。
             * 中排明确偏离仍撤销增量，单侧探头不能单独触发此退路。 */
            if ((mid_valid && abs_i16(mid_error) <= 50) ||
                (route == UPPER_IN && !mid_valid && physical_mask == 4u &&
                 centered_ticks >= CONNECTOR_FAST_VOTES)) {
                if (straight_votes < cruise_ticks) straight_votes++;
            } else if (straight_votes) straight_votes--;
            /* 确认直道后逐拍提高共同轮速，轻微偏移仍保留左右差速。 */
            boost = (CONNECTOR_CRUISE_SPEED - TRACK_REFERENCE_SPEED) * straight_votes / cruise_ticks;
            /* 仅中心窄线连续稳定时提高连接直道速度。 */
            if (physical_mask != 4u || front_sample_now != 4u || straight_votes < cruise_ticks) {
                if (boost > CONNECTOR_FOLLOW_LIMIT - TRACK_REFERENCE_SPEED) boost = CONNECTOR_FOLLOW_LIMIT - TRACK_REFERENCE_SPEED;
            }
            if (boost > TRACK_SPEED_LIMIT - left) boost = TRACK_SPEED_LIMIT - left;
            if (boost > TRACK_SPEED_LIMIT - right) boost = TRACK_SPEED_LIMIT - right;
            left += boost;
            right += boost;
        } else {
            /* Brief sensor gaps should not restart the entire cruise ramp. */
            straight_votes = straight_votes > 3u ? straight_votes - 3u : 0u;
        }
        {
            /* 两只同侧轮共享速度目标。各自从同一原目标计算，助力不会叠加。
             * 离开转弯或恢复控制时，从新的观测窗口重新判断。 */
            if ((corner || ordinary_arc) && !hold_output && !missing) {
                uint32_t now = g_control_ticks, frame = at8236_encoder_frame();
                int16_t sent_l = output_left, sent_r = output_right;
                int16_t rear_l = left, rear_r = right;
                int16_t limit = corner ? BRANCH_WHEEL_LIMIT + TURN_ASSIST_STEP : TRACK_REFERENCE_SPEED;
                if (!previous_turn) sent_l = sent_r = 0;
                monitored_turn = 1;
                /* 5..8 记录首先达到超时的通道 A..D，便于停车后查接线和轮轴。 */
                if (check_turn_wheel(AT8236_CH_FL, sent_l, &left, limit, now, frame)) fault = 5 + AT8236_CH_FL;
                else if (check_turn_wheel(AT8236_CH_RL, sent_l, &rear_l, limit, now, frame)) fault = 5 + AT8236_CH_RL;
                else if (check_turn_wheel(AT8236_CH_FR, sent_r, &right, limit, now, frame)) fault = 5 + AT8236_CH_FR;
                else if (check_turn_wheel(AT8236_CH_RR, sent_r, &rear_r, limit, now, frame)) fault = 5 + AT8236_CH_RR;
                if (fault) {
                    stop = 1;
                    left = right = output_left = output_right = 0;
                    base = steer = 0;
                    signal_led_on();
                } else {
                    if (abs_i16(rear_l) > abs_i16(left)) left = rear_l;
                    if (abs_i16(rear_r) > abs_i16(right)) right = rear_r;
                }
            }
        }
        if (!stop && !missing && !hold_output && !rejoining && !obstacle_nearby &&
            !(road_curve && corner) && !filter_old_entry && !exit_guard && single_line &&
            ((route == UPPER_OUT) ||
             ((zone == ZONE_CRUISE || zone == ZONE_CORNER) &&
              route != LOWER_FIRST && route != LOWER_CLEAR && route != LOWER_IN))) {
            int16_t extra = line_turn_ramp(physical_mask, g_control_ticks);
            int16_t limit = corner ? CORNER_WHEEL_LIMIT : TRACK_SPEED_LIMIT;
            if (extra) {
                left -= extra;
                right += extra;
                if (left > limit) left = limit;
                if (left < -limit) left = -limit;
                if (right > limit) right = limit;
                if (right < -limit) right = -limit;
            }
        }
        /* Ordinary narrow lines only. Increase differential by 12.5%,
         * keeping the existing wheel ramps and excluding ring/avoidance. */
        if (!stop && !small_loop && zone == ZONE_CRUISE && single_line &&
            !hold_output && !missing && !exit_guard && !rejoining && !obstacle_nearby &&
            !filter_old_entry && !fork && !g_car.avoid.handoff_guard &&
            ((route == START_X && !g_car.avoid.completed) || route == UPPER_IN ||
            route >= RETURN_X) && physical_mask != 4u) {
            int16_t extra = (right - left) / 16;
            left -= extra;
            right += extra;
            if (left > TRACK_SPEED_LIMIT) left = TRACK_SPEED_LIMIT;
            if (right > TRACK_SPEED_LIMIT) right = TRACK_SPEED_LIMIT;
            if (left < -TRACK_SPEED_LIMIT) left = -TRACK_SPEED_LIMIT;
            if (right < -TRACK_SPEED_LIMIT) right = -TRACK_SPEED_LIMIT;
        }
        /* Remove excess forward demand before the wheel ramps so both
         * wheels have room to respond even at the return speed ceiling. */
        if (route >= RETURN_X && !loop_tail && !stop && !missing && !hold_output &&
            !obstacle_nearby && !rejoining && left + right > 2 * SMALL_LOOP_SPEED) {
            int16_t trim = (left + right) / 2 - SMALL_LOOP_SPEED;
            left -= trim;
            right -= trim;
        }
        if (small_loop && !stop) {
            int16_t old = (output_right - output_left) / 2;
            int16_t limit = TRACK_SPEED_LIMIT - SMALL_LOOP_SPEED;
            int16_t diff = (right - left) * SMALL_LOOP_GAIN_PCT / 200;
            /* A single stripe can span two adjacent probes. Keep curvature
             * through the overlap instead of alternating pivot and straight. */
            /* 出口横线经过车头时，中央见黑不能直接清零弯道差速。
             * 只短暂保留最近实际转向。脱离中央的偏线信号立即优先。 */
            if (single_line && !(physical_mask & 4u) && old &&
                ((old > 0 && (physical_mask & 3u)) || (old < 0 && (physical_mask & 24u)))) {
                bend_trim = old > 0 ? 65 : -65;
                bend_tick = g_control_ticks;
            }
            if (bend_trim && g_control_ticks - bend_tick <= 150u / CONTROL_PERIOD_MS &&
                (physical_mask & 4u) &&
                (physical_mask == 4u || (x_enabled == X_EXIT && exit_scan))) {
                diff = bend_trim;
            } else if (single_line) {
                if (physical_mask == 4u) {
                    diff = abs_i16(old) <= 5 ? 0 : old * 2 / 3;
                } else {
                    int16_t side = (physical_mask & 3u) ? 1 : -1;
                    int16_t demand = (physical_mask & 17u) ? 200 :
                                     (physical_mask & 4u) ? 76 : 128;
                    if (side * diff > demand) demand += (side * diff - demand) / 4;
                    diff = side * demand;
                }
            }
            diff = approach_command(old, diff, CROSS_TURN_STEP, CROSS_TURN_STEP);
            if (diff > limit) diff = limit;
            if (diff < -limit) diff = -limit;
            base = SMALL_LOOP_SPEED;
            steer = diff;
            output_left = base - diff;
            output_right = base + diff;
            straight_votes = 0;
        } else {
            uint8_t road_side = road_curve && corner && single_line ? physical_mask : 0;
            uint8_t connector = route == UPPER_IN && !crossing;
            output_left = ramp_wheel(output_left, left, -1, corner, branch_lock,
                                     rolling_corner, road_side, connector);
            output_right = ramp_wheel(output_right, right, 1, corner, branch_lock,
                                      rolling_corner, road_side, connector);
        }
    }
    /* 接近交点：高速窗口结束后必须真正降低轮令。仅撤掉巡航加成仍会给出基准高速。
     * 原始探头先于多数滤波看到宽线。即便交点投票尚未解锁，也先收速。 */
    if (route == UPPER_IN && !crossing && !leaving_loop) {
        uint32_t travel = g_car.odom.distance_mm - connector_start;
        uint8_t raw = g_car.sensor.raw & 31u;
        uint8_t clusters = raw & ~(raw << 1);
        int16_t limit = CONNECTOR_CRUISE_SPEED;
        if (cross_pattern || (clusters & (clusters - 1u)) || (raw & (raw >> 1) & (raw >> 2)))
            junction_slow_ticks = 12u;
        if (g_car.odom.distance_mm != connector_motion_mm) {
            connector_motion_mm = g_car.odom.distance_mm;
            connector_motion_tick = g_control_ticks;
        }
        if (travel >= CONNECTOR_FAST_MM)
            limit = CONNECTOR_FOLLOW_LIMIT;
        else if (travel > CONNECTOR_FAST_MM / 2u)
            limit -= (int32_t)(limit - CONNECTOR_FOLLOW_LIMIT) * (travel - CONNECTOR_FAST_MM / 2u) / (CONNECTOR_FAST_MM / 2u);
        /* 进入分叉提前收至小圈速度，避免先压到150又恢复228。
         * 普通偏差不重复踩刹车，旧轮速过高时逐拍收回。 */
        if (junction_slow_ticks) {
            junction_slow_ticks--;
            straight_votes = 0;
            limit = SMALL_LOOP_SPEED;
        }
        if (!stop && !missing && !obstacle_nearby && !rejoining &&
            (g_control_ticks - connector_motion_tick) * CONTROL_PERIOD_MS < 5000u) {
            if (output_left > limit) output_left = approach_command(previous_left, limit, OUTPUT_RAMP_ACCEL, 24);
            if (output_right > limit) output_right = approach_command(previous_right, limit, OUTPUT_RAMP_ACCEL, 24);
        } else {
            if ((g_control_ticks - connector_motion_tick) * CONTROL_PERIOD_MS >= 5000u) limit = UPPER_LOOP_LIMIT;
            if (output_left > limit) output_left = limit;
            if (output_right > limit) output_right = limit;
        }
    } else junction_slow_ticks = 0;
    if (!stop && state == RUN_FINISH) output_left = output_right = base;
    /* 出岛时中央已接线，消除轮速斜坡遗留的左右差速。 */
    if (!stop && tangent_guard && output_right > output_left) {
        /* 即使目标差速已经清零，两个轮速斜坡也可能继续左转；
         * 在实际发送处消除旧左差速，同时保留本拍平均前进量。 */
        output_left = output_right = (output_left + output_right) / 2;
    } else if (!stop && route == UPPER_IN && (crossing || leaving_loop) &&
        physical_mask == 4u && mid_valid && abs_i16(mid_error) <= 50 && steer == 0) {
        int16_t mean = (output_left + output_right) / 2;
        output_left = (output_left + mean) / 2;
        output_right = (output_right + mean) / 2;
    }
publish_wheels:
    /* 路口识别只推进路线。下方两个十字由直道策略接管最终轮令，
     * 上方小圈和环岛沿用各自的弯道策略。避障、停车和故障优先。 */
    if (!stop && !fault && state == RUN_LINEFOLLOW) {
        uint8_t lower_pass = (route == START_X && front_sample_now == 31u) ||
            (route == LOWER_FIRST && crossing) ||
            (route == RETURN_X && hold_return && !corner) ||
            (route == FINISH_BLOCK && (!end_ready || wide_count));
        if (lower_pass && !obstacle_nearby && !rejoining) {
            base = output_left = output_right = route >= RETURN_X ? SMALL_LOOP_SPEED :
                (pass_speed > 0 ? pass_speed : TRACK_REFERENCE_SPEED);
            steer = 0;
        } else if (route == FINISH_BLOCK && !end_ready) {
            base = output_left = output_right = BASE_SPEED_ALIGN;
            steer = 0;
        }
    }
    /* Return straight: cap mean independently of steering, including
     * shortcuts through publish_wheels. Never accelerate a slow recovery. */
    if (!stop && !fault && state == RUN_LINEFOLLOW && route >= RETURN_X &&
        !loop_tail && !rejoining && !obstacle_nearby && !missing && !hold_output) {
        int16_t mean = (output_left + output_right) / 2;
        int16_t prev = (previous_left + previous_right) / 2;
        int16_t diff = (output_right - output_left) / 2;
        int16_t old = (previous_right - previous_left) / 2;
        /* Give every clear front stripe steering authority, even if the
         * finish approach has bypassed the normal tracking calculation. */
        if (!crossing && !corner && single_line && physical_mask == front_sample_now &&
            physical_mask != 4u && !wide_count) {
            int16_t side = (physical_mask & 3u) ? 1 : -1;
            int16_t minimum = (physical_mask & 17u) ? 110 : (physical_mask & 4u) ? 28 : 65;
            if (side * diff < minimum) diff = side * minimum;
        }
        if (mean > SMALL_LOOP_SPEED) mean = SMALL_LOOP_SPEED;
        if (mean > prev + 4 && prev >= 0) mean = prev + 4;
        if (!corner && !crossing && !hold_return && single_line && physical_mask == front_sample_now) {
            diff = approach_command(old, diff, 8, 8);
        }
        base = mean;
        steer = diff;
        output_left = mean - diff;
        output_right = mean + diff;
    }
    previous_stop = stop;
    send_wheel_command(output_left, output_right);
    if (ring_event && !fault && state != RUN_FINISH) oled_show_ring(ring_event);
    /* L/R报告实际限幅和平滑后的命令，而非限幅前的理论值。 */
    /* 回放保留五个探头的真实滤波结果，便于看到被忽略的右侧直线。 */
    send_telemetry_if_due(g_car.sensor.error, steer, base, output_left, output_right,
                          sampled_mask, route, fault || state == RUN_FINISH);
    if (fault) {
        /* 故障提示不被常规E/L/R刷新覆盖；只写一次，避免阻塞控制。 */
        if (shown_fault != fault) {
            static const char * const stalled[] = {"STALL A", "STALL B", "STALL C", "STALL D"};
            oled_show_status("STOP", fault >= 5 ? stalled[fault - 5] : fault == 1 ? "LOST LINE" :
                             fault == 2 ? "TURN TIMEOUT" : "WIDE LINE");
            shown_fault = fault;
        }
    } else if (state == RUN_FINISH) {
        if (shown_fault != 3u) {
            oled_show_status("STOP", "END");
            shown_fault = 3u;
        }
    } else if (route == FINISH_BLOCK) {
        if (!final_display) { oled_show_status("crossing 2","END RUN"); final_display=1; }
        else if (end_ready && final_display==1) { oled_show_ring("END WAIT  "); final_display=2; }
    } else if (g_car.avoid.state == AVOID_PARALLEL || g_car.avoid.state == AVOID_BYPASS) {
        /* 绕障扫掠诊断：显示当前角度距离和阶段。 */
        static uint32_t side_oled_tick;
        if (g_control_ticks - side_oled_tick >= 100u / CONTROL_PERIOD_MS) {
            side_oled_tick = g_control_ticks;
            oled_show_side(g_car.avoid.side_cm, (uint8_t)g_car.avoid.state,
                           servo_get_angle());
        }
    } else if (ultrasonic_get_distance_cm() > 0u && ultrasonic_get_distance_cm() <= 20u) {
        /* 接近障碍时显示 CM/避障阶段/前排误差，方便实车判断有没有测到。 */
        static uint32_t cm_oled_tick;
        if (g_control_ticks - cm_oled_tick >= 100u / CONTROL_PERIOD_MS) {
            cm_oled_tick = g_control_ticks;
            oled_show_distance(ultrasonic_get_distance_cm(),
                               (uint8_t)g_car.avoid.state, g_car.sensor.error,
                               physical_mask,
                               (uint8_t)((corner ? 1u : 0u) | (crossing ? 2u : 0u) |
                                         (wide ? 4u : 0u) | (exit_guard ? 8u : 0u)),
                               (uint8_t)centered_ticks, g_car.sensor.raw,
                               servo_at_front(), servo_get_angle());
        }
    } else {
        update_oled_if_due(g_car.sensor.error, output_left, output_right);
    }
}
/* 上电后进入这里。
 * 初始化只做一次；
 * while 循环不断收串口。
 * 主循环看见节拍改变才做一次控制，因此循环转了多少圈不等于过去多少毫秒。 */
int main(void)
{
    uint32_t last_tick = 0, encoder_request_tick = 0;
    uint8_t last_display_ms = 0, query_pending = 0;

    /* 模块初始化 */
    car_init();

    while (1) {
        /* 解析 AT8236 返回帧，更新四个编码器计数。 */
        at8236_poll();
#if USE_BLUETOOTH
        /* 处理来自蓝牙或 USB-TTL 的 PID 调参命令。 */
        bluetooth_poll();
        {
            uint8_t request = bluetooth_take_dump_request();
            if (request) start_dump(request == 2u);
        }
        if (trace_frozen) {
            replay_step();
            continue; /* 回放结束保持停车，再发DUMP重播，复位开始新一轮。 */
        }
#endif

        /* 每出现新的 10 ms 节拍，执行一次循迹控制。 */
        /* 节拍计数就是中断写入的通知标志。只读一次，处理期间到达的
         * 新节拍留给下次主循环；不会对同一份传感器读数重复投票。 */
        uint32_t pending_tick = g_control_ticks;
        if (pending_tick != last_tick) {
            /* TIM2是测距用的1MHz自由运行计数器，只读，不清零。 */
            uint16_t begin = TIM_GetCounter(ULTRASONIC_TIM);
            uint16_t elapsed_us;
            g_car.missed_ticks += pending_tick - last_tick - 1u;
            last_tick = pending_tick;
            last_display_ms = 0;
            control_step();
            elapsed_us = (uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - begin);
            if (elapsed_us > g_car.max_control_us) g_car.max_control_us = elapsed_us;

            query_pending = encoder_query_due(last_tick, encoder_request_tick);
        } else if (query_pending && control_ms <= CONTROL_PERIOD_MS - 4u &&
                   at8236_tx_ready()) {
            /* 先发轮速，约 3 ms 后 DMA 空闲时再发查询。预留完整的发送时间，
             * 防止另一条长报文跨到下一拍，阻塞电机更新。 */
            query_pending = 0;
            encoder_request_tick = last_tick;
            at8236_read_encoder();
        } else {
            /* 每毫秒最多写一个小块，最后两毫秒留给下一次采样。 */
            uint8_t ms = control_ms;
            if (ms != last_display_ms && ms > 0 && ms < CONTROL_PERIOD_MS - 2u) {
                last_display_ms = ms;
                oled_service();
            }
        }
    }
}
