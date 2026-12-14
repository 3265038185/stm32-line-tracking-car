/**
 ******************************************************************************
 * @file    ultrasonic.c
 * @brief   HC-SR04 测距。Echo 高电平时间 → 距离。TIM2 计数 1MHz(1µs)。
 *           TIM2自由运行；EXTI只记录本次触发后的有效边沿。
 *           距离换算：cm = 高电平时间(µs) / 58（声速 340m/s 往返）。
 ******************************************************************************
 */
/* 初学者导读
 * 一次读数包含方向、测量时刻和距离：舵机刚开始转动时收到的回波不能直接解释为新方向的距离。调用者区分没有新结果、一次无有效回波、有效厘米数；多次主循环读取同一结果不能算多次确认。
 */
#include "ultrasonic.h"
#include "car_config.h"

/*
 * 【超声波基础】Trig 是启动脉冲，Echo 高电平宽度是声波往返时间；
 * TIM2 每 1 us 计数一次，所以下降沿读取的计数就是微秒数；
 * 距离约等于微秒数除以 58，单位是厘米。
 */

static volatile uint16_t s_distance_cm = 0;   /* 最近一次结果 */
enum { ECHO_IDLE, ECHO_WAIT_RISE, ECHO_WAIT_FALL, ECHO_READY };
static volatile uint8_t echo_state;
static volatile uint16_t rise_us, pulse_us;

/*
 * volatile 告诉编译器：变量可能被中断程序异步修改，
 * 每次使用都要重新从内存读取，不能擅自缓存到寄存器。
 */

static void tim2_init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    RCC_APB1PeriphClockCmd(ULTRASONIC_RCC, ENABLE);

    /* TIM2 定时器时钟 = 72MHz（APB1 预分频=2 时 ×2）：PSC=71 → 1MHz，1 tick=1µs */
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = (SYSCLK_HZ / 1000000) - 1;   /* 71 */
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_Period        = 0xFFFF;                          /* 最大 65535µs */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(ULTRASONIC_TIM, &tb);
    TIM_Cmd(ULTRASONIC_TIM, ENABLE);   /* 自由运行，16位时间戳相减可跨一次回绕 */
}

void ultrasonic_init(void)
{
    GPIO_InitTypeDef   g;
    EXTI_InitTypeDef   exti;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* Trig 输出推挽 */
    GPIO_StructInit(&g);
    g.GPIO_Pin  = TRIG_PIN;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(TRIG_PORT, &g);
    GPIO_ResetBits(TRIG_PORT, TRIG_PIN);

    /* PC14 不是 5V 容忍脚，HC-SR04 Echo 必须先分压到 3.3V。 */
    g.GPIO_Pin  = ECHO_PIN;
    g.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(ECHO_PORT, &g);

    /* Echo → EXTI14，双边沿触发 */
    GPIO_EXTILineConfig(ECHO_EXTI_PORT_SRC, ECHO_EXTI_PIN_SRC);
    EXTI_StructInit(&exti);
    exti.EXTI_Line    = ECHO_EXTI_LINE;
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    tim2_init();
    /* NVIC */
    NVIC_InitTypeDef nv;
    nv.NVIC_IRQChannel = ECHO_EXTI_IRQn;
    nv.NVIC_IRQChannelPreemptionPriority = 1;
    nv.NVIC_IRQChannelSubPriority = 1;
    nv.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nv);

}

void ultrasonic_trigger(void)
{
    /* HC-SR04 要求 Trig 至少保持高电平 10 us。 */
    uint16_t start;
    echo_state = ECHO_WAIT_RISE;
    GPIO_SetBits(TRIG_PORT, TRIG_PIN);
    start = TIM_GetCounter(ULTRASONIC_TIM);
    while ((uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - start) < 12u) {}
    GPIO_ResetBits(TRIG_PORT, TRIG_PIN);
}

/* 每次触发只交付一个结果。超时清零，避免把同一个近回波重复计算。 */
int16_t ultrasonic_poll(uint32_t tick)
{
    static uint32_t trigger_tick;
    int16_t result = -1;
    if (echo_state == ECHO_READY) {
        uint16_t width = pulse_us;
        /* Echo 的高电平覆盖声波往返时间。
         * 约 58 微秒对应单程 1 厘米；
         * 例如 580 微秒得到 10 厘米。
         * 0 表示本次无有效距离，-1 表示本拍没有新结果，两者在避障里用途不同。 */
        s_distance_cm = (width >= 116u && width <= 23200u) ? width / 58u : 0u;
        echo_state = ECHO_IDLE;
        result = (int16_t)s_distance_cm;
    } else if (echo_state != ECHO_IDLE && tick - trigger_tick >= 40u / CONTROL_PERIOD_MS) {
        echo_state = ECHO_IDLE;
        s_distance_cm = 0;
        result = 0;
    }
    if (tick - trigger_tick >= 70u / CONTROL_PERIOD_MS) {
        trigger_tick = tick;
        ultrasonic_trigger();
    }
    return result;
}

uint16_t ultrasonic_get_distance_cm(void)
{
    return s_distance_cm;
}

void ultrasonic_echo_exti_handler(void)
{
    if (EXTI_GetITStatus(ECHO_EXTI_LINE) == RESET) return;
    EXTI_ClearITPendingBit(ECHO_EXTI_LINE);

    if (GPIO_ReadInputDataBit(ECHO_PORT, ECHO_PIN) == Bit_SET) {
        if (echo_state == ECHO_WAIT_RISE) {
            rise_us = TIM_GetCounter(ULTRASONIC_TIM);
            echo_state = ECHO_WAIT_FALL;
        }
    } else if (echo_state == ECHO_WAIT_FALL) {
        /* TIM 计数每微秒加 1。
         * 用下降沿时刻减去上升沿时刻得到高电平宽度；
         * 转回 uint16_t 后，计数器在这次短测量中跨越一次最大值也能求差。 */
        pulse_us = (uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - rise_us);
        echo_state = ECHO_READY;
    }
}

/* ============================= SG90 舵机 / 云台扫描 =============================
 * 舵机信号接 PA6（TIM3_CH1），50 Hz、0.5~2.5 ms 对应 0~180°。
 * 扫描为非阻塞状态机：每 10 ms 控制拍推进一步，超声波仍由 ultrasonic_poll
 * 按 70 ms 周期触发；舵机停稳后再取该角度的距离。
 * 扫描只在停车状态使用（上电起步前、终点/故障后，或 STOP 时手动 SCAN）。
 */
#if SERVO_ENABLE

enum { SERVO_SCAN_IDLE, SERVO_SCAN_SETTLE, SERVO_SCAN_MEASURE, SERVO_SCAN_RETURN };
enum { SERVO_RADAR_IDLE, SERVO_RADAR_SETTLE, SERVO_RADAR_MEASURE, SERVO_RADAR_RETURN };

static uint8_t  s_servo_angle;
static uint8_t  s_scan_state;
static uint8_t  s_scan_angle;
static uint8_t  s_scan_request;
static uint8_t  s_scan_done;
static uint16_t s_scan_min_cm;
static uint8_t  s_scan_min_deg;
static uint32_t s_scan_tick;
static int8_t   s_scan_dir;    /* +1 递增，-1 递减 */
static uint8_t  s_scan_steps;  /* 起点测完后还需要移动的步数 */
static uint8_t  s_radar_state;
#if SERVO_RADAR_ENABLE
static uint32_t s_radar_tick;
static uint32_t s_radar_next;
#endif
/* 手动/避障切角后的稳定窗口：期间正前测距不可信，主程序不能把 echo
 * 当作前方障碍距离。 */
static uint8_t  s_move_wait;
static uint32_t s_move_tick;
static uint16_t s_radar_min_cm;
static uint8_t  s_radar_min_deg;
static uint8_t  s_radar_done;

/* 绕障扫掠：正前 ↔ 右侧 连续慢扫。 */
enum { SERVO_SWEEP_IDLE, SERVO_SWEEP_SETTLE, SERVO_SWEEP_MEASURE };
static uint8_t  s_sweep_state;
static uint8_t  s_sweep_angle;
static int8_t   s_sweep_dir;
static uint32_t s_sweep_tick;
static uint16_t s_sweep_min_cm;
static uint8_t  s_sweep_min_deg;
static uint8_t  s_sweep_side_missing;
static uint8_t  s_sweep_cycle_done;
static int16_t  s_sweep_cycle_min_cm;
static uint8_t  s_sweep_cycle_deg;
static uint8_t  s_sweep_front_blocked;

/* 逻辑角度 → 0.5~2.5 ms 比较值；SERVO_MIRROR=1 时方向翻转。 */
static void servo_pulse(uint8_t deg)
{
    uint32_t pulse;
    if (deg > 180u) deg = 180u;
    s_servo_angle = deg;
#if SERVO_MIRROR
    pulse = SERVO_PULSE_MAX_US -
            (uint32_t)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) * deg / 180u;
#else
    pulse = SERVO_PULSE_MIN_US +
            (uint32_t)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) * deg / 180u;
#endif
    /* SPL 最终写 TIM3_CCR1。计数频率 1 MHz，此处 1500 代表 1.5 ms 高电平，ARR 决定的 20 ms 周期独立。 */
    TIM_SetCompare1(SERVO_TIM, (uint16_t)pulse);
}

/* 初始化阶段的短延时：此时 SysTick 还没开始，用 TIM2 的 1 µs 计数，
 * 逐毫秒比较，避免 16 位计数一次跨越过长的毫秒数。只在自检使用。 */
#if SERVO_BOOT_TEST
static void servo_delay_ms(uint16_t ms)
{
    while (ms--) {
        uint16_t start = TIM_GetCounter(ULTRASONIC_TIM);
        uint32_t guard = 0;
        while ((uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - start) < 1000u) {
            /* TIM2 若没在计数（初始化失败），最多等到上限就放行，不能卡住启动。 */
            if (++guard > 200000ul) return;
        }
    }
}
#endif

void servo_init(void)
{
    GPIO_InitTypeDef      g;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef     oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(SERVO_RCC, ENABLE);

    /* PA6 复用推挽输出，默认映射就是 TIM3_CH1，不需要 AFIO 重映射。 */
    GPIO_StructInit(&g);
    g.GPIO_Pin   = SERVO_PIN;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SERVO_PORT, &g);

    /* 定时器时钟 72 MHz：PSC=71 → 1 MHz，ARR=19999 → 20 ms（50 Hz）。 */
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler     = (SYSCLK_HZ / 1000000) - 1;
    tb.TIM_Period        = SERVO_PERIOD_US - 1u;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(SERVO_TIM, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = SERVO_PULSE_MIN_US;
    TIM_OC1Init(SERVO_TIM, &oc);
    TIM_OC1PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(SERVO_TIM, ENABLE);


    s_scan_state = SERVO_SCAN_IDLE;
    s_scan_request = 0;
    s_scan_done = 0;
    s_radar_state = SERVO_RADAR_IDLE;
#if SERVO_RADAR_ENABLE
    s_radar_next = 0;
#endif
    s_radar_done = 0;
    s_move_wait = 0;
    s_move_tick = 0;
    /* 启动前将正前脉宽装入活动寄存器，首个周期也不输出端点脉冲。 */
    servo_pulse(SERVO_FRONT_DEG);
    TIM_GenerateEvent(SERVO_TIM, TIM_EventSource_Update);
    TIM_Cmd(SERVO_TIM, ENABLE);
#if SERVO_BOOT_TEST
    /* 上电自检：正前 → 右侧 → 正前。看到这一下说明 TIM3_CH1 的脉宽、
     * 舵机供电和共地都通；看不到时先查这三项，不要先怀疑避障状态机。 */
    servo_delay_ms(300);
    servo_pulse(SERVO_AVOID_LOOK_DEG);
    servo_delay_ms(450);
    servo_pulse(SERVO_FRONT_DEG);
    servo_delay_ms(300);
#endif
}

void servo_set_angle(uint8_t deg)
{
    /* 手动指定角度时终止正在进行的扫描/雷达，避免多个状态互相抢舵机。 */
    s_scan_state = SERVO_SCAN_IDLE;
    s_scan_request = 0;
    s_radar_state = SERVO_RADAR_IDLE;
    s_sweep_state = SERVO_SWEEP_IDLE;
#if SERVO_RADAR_ENABLE
    s_radar_next = 0;
#endif
    if (deg > 180u) deg = 180u;
    if (deg != s_servo_angle) {
        servo_pulse(deg);
        s_move_wait = 1;
        s_move_tick = 0;
    }
}

uint8_t servo_get_angle(void)
{
    return s_servo_angle;
}

void servo_scan_request(void)
{
    if (s_scan_state == SERVO_SCAN_IDLE) s_scan_request = 1;
}

uint8_t servo_scan_active(void)
{
    return s_scan_state != SERVO_SCAN_IDLE;
}

uint8_t servo_scan_take_done(void)
{
    uint8_t done = s_scan_done;
    s_scan_done = 0;
    return done;
}

uint16_t servo_scan_min_cm(void)
{
    return s_scan_min_cm;
}

uint8_t servo_scan_min_deg(void)
{
    return s_scan_min_deg;
}

/* 传感器是否还在正前，且没有任何扫描/雷达在动它。
 * 只有为 1 时，主程序才把超声波结果当作前方距离使用。 */
uint8_t servo_at_front(void)
{
    return (uint8_t)(s_servo_angle == SERVO_FRONT_DEG &&
                     s_scan_state == SERVO_SCAN_IDLE &&
                     s_radar_state == SERVO_RADAR_IDLE &&
                     s_sweep_state == SERVO_SWEEP_IDLE &&
                     !s_move_wait);
}

uint8_t servo_radar_active(void)
{
    return (uint8_t)(s_radar_state != SERVO_RADAR_IDLE);
}

uint8_t servo_side_ready(void)
{
    return (uint8_t)(s_servo_angle == SERVO_AVOID_LOOK_DEG &&
                     !s_move_wait &&
                     s_scan_state == SERVO_SCAN_IDLE &&
                     s_radar_state == SERVO_RADAR_IDLE &&
                     s_sweep_state == SERVO_SWEEP_IDLE);
}

uint8_t servo_radar_take_done(void)
{
    uint8_t done = s_radar_done;
    s_radar_done = 0;
    return done;
}

uint16_t servo_radar_min_cm(void)
{
    return s_radar_min_cm;
}

uint8_t servo_radar_min_deg(void)
{
    return s_radar_min_deg;
}

void servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow)
{
#if SERVO_RADAR_ENABLE
    if (s_radar_state == SERVO_RADAR_IDLE) {
        if (!allow) return;
        if (s_radar_next == 0u) {
            /* 第一次允许时先等一个周期，避免刚上电就转走正前。 */
            s_radar_next = now + SERVO_RADAR_PERIOD_MS / CONTROL_PERIOD_MS;
            return;
        }
        if ((int32_t)(now - s_radar_next) < 0) return;
        if (s_scan_state != SERVO_SCAN_IDLE) return;
        s_radar_min_cm = 0;
        s_radar_min_deg = SERVO_RADAR_ANGLE_DEG;
        s_radar_done = 0;
        servo_pulse(SERVO_RADAR_ANGLE_DEG);
        s_radar_state = SERVO_RADAR_SETTLE;
        s_radar_tick = now;
        return;
    }

    /* 前方不再安全（进入避障/近障碍/离开循迹）时立即回正，
     * 不等本次右看测完。 */
    if (!allow && s_radar_state != SERVO_RADAR_RETURN) {
        servo_pulse(SERVO_FRONT_DEG);
        s_radar_state = SERVO_RADAR_RETURN;
        s_radar_tick = now;
        return;
    }

    switch (s_radar_state) {
    case SERVO_RADAR_SETTLE:
        if (now - s_radar_tick >= SERVO_RADAR_SETTLE_MS / CONTROL_PERIOD_MS) {
            s_radar_state = SERVO_RADAR_MEASURE;
            s_radar_tick = now;
        }
        break;
    case SERVO_RADAR_MEASURE:
        if (echo_cm > 0) {
            s_radar_min_cm = (uint16_t)echo_cm;
            s_radar_min_deg = SERVO_RADAR_ANGLE_DEG;
            servo_pulse(SERVO_FRONT_DEG);
            s_radar_state = SERVO_RADAR_RETURN;
            s_radar_tick = now;
        } else if (now - s_radar_tick >= SERVO_RADAR_MEASURE_MS / CONTROL_PERIOD_MS) {
            /* 无回波也算一次结果：该方向为空。 */
            s_radar_min_cm = 0;
            s_radar_min_deg = SERVO_RADAR_ANGLE_DEG;
            servo_pulse(SERVO_FRONT_DEG);
            s_radar_state = SERVO_RADAR_RETURN;
            s_radar_tick = now;
        }
        break;
    case SERVO_RADAR_RETURN:
        if (now - s_radar_tick >= SERVO_RADAR_SETTLE_MS / CONTROL_PERIOD_MS) {
            s_radar_state = SERVO_RADAR_IDLE;
            s_radar_done = 1;
            s_radar_next = now + SERVO_RADAR_PERIOD_MS / CONTROL_PERIOD_MS;
        }
        break;
    default:
        s_radar_state = SERVO_RADAR_IDLE;
        break;
    }
#else
    (void)now;
    (void)echo_cm;
    (void)allow;
#endif
}

void servo_sweep_begin(uint32_t now)
{
#if SERVO_AVOID_LOOK_ENABLE
    /* S4切入S5时继续当前扫程，保留已采样的距离和正前制动标志。 */
    if (s_sweep_state != SERVO_SWEEP_IDLE) return;
    /* 扫掠和停车扫描/雷达共用舵机，开始扫掠时终止其它模式。 */
    s_scan_state = SERVO_SCAN_IDLE;
    s_scan_request = 0;
    s_radar_state = SERVO_RADAR_IDLE;
#if SERVO_RADAR_ENABLE
    s_radar_next = 0;
#endif
    s_sweep_angle = SERVO_SWEEP_HIGH_DEG;
    s_sweep_dir = -1;
    servo_pulse(s_sweep_angle);
    s_sweep_state = SERVO_SWEEP_SETTLE;
    s_sweep_tick = now;
    s_sweep_min_cm = 0;
    s_sweep_min_deg = 0;
    s_sweep_side_missing = 0;
    s_sweep_cycle_done = 0;
    s_sweep_cycle_min_cm = 0;
    s_sweep_cycle_deg = 0;
    s_sweep_front_blocked = 0;
#else
    (void)now;
    servo_set_angle(SERVO_FRONT_DEG);
#endif
}

void servo_sweep_stop(uint32_t now)
{
    s_sweep_state = SERVO_SWEEP_IDLE;
    s_sweep_front_blocked = 0;
    servo_set_angle(SERVO_FRONT_DEG);
    (void)now;
}

uint8_t servo_sweep_active(void)
{
    return (uint8_t)(s_sweep_state != SERVO_SWEEP_IDLE);
}

uint8_t servo_sweep_front_blocked(void)
{
    return s_sweep_front_blocked;
}


uint8_t servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg)
{
    if (!s_sweep_cycle_done) return 0;
    *min_cm = s_sweep_cycle_min_cm;
    *min_deg = s_sweep_cycle_deg;
    s_sweep_cycle_done = 0;
    return 1;
}

static void sweep_advance(uint32_t now)
{
    int16_t next = (int16_t)s_sweep_angle +
                   (int16_t)s_sweep_dir * (int16_t)SERVO_SWEEP_STEP_DEG;
    /* 先夹到边界，让最低/最高角也真正停一拍测量；到边界后
     * 下一拍才发布本趟并反向，避免直接跨过右侧端点。 */
    if (next < (int16_t)SERVO_SWEEP_LOW_DEG) next = (int16_t)SERVO_SWEEP_LOW_DEG;
    if (next > (int16_t)SERVO_SWEEP_HIGH_DEG) next = (int16_t)SERVO_SWEEP_HIGH_DEG;
    if (next == (int16_t)s_sweep_angle) {
        /* 一整趟扫完：发布该趟最近距离，反向继续扫。 */
        /* 明确的近障优先；判净空要求本趟侧区采样均有正距离。 */
        s_sweep_cycle_min_cm = (s_sweep_side_missing && s_sweep_min_cm > AVOID_SIDE_PRESENT_CM)
                             ? 0 : (int16_t)s_sweep_min_cm;
        s_sweep_cycle_deg = s_sweep_min_deg;
        s_sweep_cycle_done = 1;
        s_sweep_side_missing = 0;
        s_sweep_min_cm = 0;
        s_sweep_min_deg = 0;
        s_sweep_dir = (int8_t)-s_sweep_dir;
        next = (int16_t)s_sweep_angle +
               (int16_t)s_sweep_dir * (int16_t)SERVO_SWEEP_STEP_DEG;
        if (next < (int16_t)SERVO_SWEEP_LOW_DEG) next = (int16_t)SERVO_SWEEP_LOW_DEG;
        if (next > (int16_t)SERVO_SWEEP_HIGH_DEG) next = (int16_t)SERVO_SWEEP_HIGH_DEG;
    }
    s_sweep_angle = (uint8_t)next;
    servo_pulse(s_sweep_angle);
    s_sweep_state = SERVO_SWEEP_SETTLE;
    s_sweep_tick = now;
}

int16_t servo_sweep_step(uint32_t now, int16_t echo_cm)
{
    /* 只有舵机稳定且指向侧区时才返回本拍结果。-1等待，0无回波。 */
    int16_t side = -1;
    if (s_sweep_state == SERVO_SWEEP_IDLE) return -1;

    switch (s_sweep_state) {
    case SERVO_SWEEP_SETTLE:
        if (now - s_sweep_tick >= SERVO_SWEEP_SETTLE_MS / CONTROL_PERIOD_MS) {
            s_sweep_state = SERVO_SWEEP_MEASURE;
            s_sweep_tick = now;
        }
        break;
    case SERVO_SWEEP_MEASURE:
        if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG &&
            (echo_cm >= 0 || now - s_sweep_tick >= SERVO_SWEEP_MEASURE_MS / CONTROL_PERIOD_MS))
            side = echo_cm > 0 ? echo_cm : 0;
        /* 侧区其他角度只能报告近障；一次右扫只在最低角确认净空。 */
        if (s_sweep_angle != SERVO_SWEEP_LOW_DEG &&
            (side == 0 || side > (int16_t)AVOID_SIDE_PRESENT_CM)) side = -1;
        if (echo_cm >= 0) {
            if (echo_cm > 0) {
                /* 正前（只取最高角附近）太近：立即锁存，避免撞上前方障碍。 */
                if (s_sweep_angle + AVOID_SWEEP_FRONT_MARGIN_DEG >= SERVO_SWEEP_HIGH_DEG &&
                    echo_cm <= (int16_t)OBSTACLE_BRAKE_CM)
                    s_sweep_front_blocked = 1;
                if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG) {
                    if (s_sweep_min_cm == 0u || (uint16_t)echo_cm < s_sweep_min_cm) {
                        s_sweep_min_cm = (uint16_t)echo_cm;
                        s_sweep_min_deg = s_sweep_angle;
                    }
                }
            } else if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG)
                s_sweep_side_missing = 1;
            sweep_advance(now);
        } else if (now - s_sweep_tick >= SERVO_SWEEP_MEASURE_MS / CONTROL_PERIOD_MS) {
            if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG)
                s_sweep_side_missing = 1;
            sweep_advance(now);
        }
        break;
    default:
        s_sweep_state = SERVO_SWEEP_IDLE;
        break;
    }
    return side;
}

static void scan_begin(uint32_t now)
{
    uint16_t span;
    /* 扫描和雷达共用舵机，开始扫描时终止雷达。 */
    s_radar_state = SERVO_RADAR_IDLE;
    s_sweep_state = SERVO_SWEEP_IDLE;
#if SERVO_RADAR_ENABLE
    s_radar_next = 0;
#endif
    s_scan_request = 0;
    s_scan_done = 0;
    s_scan_min_cm = 0;
    s_scan_min_deg = SERVO_SCAN_START_DEG;
    s_scan_angle = SERVO_SCAN_START_DEG;
    /* 支持 0→180 和 180→0 两种扫法；用步数收尾，避免无符号角度
     * 和 0 比较时编译器报 pointless comparison。 */
    if (SERVO_SCAN_START_DEG <= SERVO_SCAN_END_DEG) {
        s_scan_dir = 1;
        span = (uint16_t)(SERVO_SCAN_END_DEG - SERVO_SCAN_START_DEG);
    } else {
        s_scan_dir = -1;
        span = (uint16_t)(SERVO_SCAN_START_DEG - SERVO_SCAN_END_DEG);
    }
    s_scan_steps = (uint8_t)((span + SERVO_SCAN_STEP_DEG - 1u) / SERVO_SCAN_STEP_DEG);
    servo_pulse(s_scan_angle);
    s_scan_state = SERVO_SCAN_SETTLE;
    s_scan_tick = now;
}

static void scan_advance(uint32_t now)
{
    int16_t next;
    if (s_scan_steps == 0u) {
        servo_pulse(SERVO_FRONT_DEG);
        s_scan_state = SERVO_SCAN_RETURN;
        s_scan_tick = now;
        return;
    }
    s_scan_steps--;
    next = (int16_t)s_scan_angle + (int16_t)s_scan_dir * (int16_t)SERVO_SCAN_STEP_DEG;
    if (s_scan_dir > 0 && next > (int16_t)SERVO_SCAN_END_DEG) next = (int16_t)SERVO_SCAN_END_DEG;
    if (s_scan_dir < 0 && next < (int16_t)SERVO_SCAN_END_DEG) next = (int16_t)SERVO_SCAN_END_DEG;
    if (next < 0) next = 0;
    if (next > 180) next = 180;
    s_scan_angle = (uint8_t)next;
    servo_pulse(s_scan_angle);
    s_scan_state = SERVO_SCAN_SETTLE;
    s_scan_tick = now;
}

void servo_scan_step(uint32_t now, int16_t echo_cm)
{
    /* 手动/避障切角后的稳定窗口，期间 servo_at_front() 返回 0。 */
    if (s_move_wait) {
        if (s_move_tick == 0u) s_move_tick = now;
        else if (now - s_move_tick >= SERVO_MOVE_SETTLE_MS / CONTROL_PERIOD_MS)
            s_move_wait = 0;
    }
    if (s_scan_state == SERVO_SCAN_IDLE) {
        if (s_scan_request) scan_begin(now);
        return;
    }

    switch (s_scan_state) {
    case SERVO_SCAN_SETTLE:
        if (now - s_scan_tick >= SERVO_SETTLE_MS / CONTROL_PERIOD_MS) {
            s_scan_state = SERVO_SCAN_MEASURE;
            s_scan_tick = now;
        }
        break;
    case SERVO_SCAN_MEASURE:
        if (echo_cm > 0) {
            if (s_scan_min_cm == 0u || (uint16_t)echo_cm < s_scan_min_cm) {
                s_scan_min_cm = (uint16_t)echo_cm;
                s_scan_min_deg = s_scan_angle;
            }
            scan_advance(now);
        } else if (now - s_scan_tick >= SERVO_MEASURE_MS / CONTROL_PERIOD_MS) {
            /* 无回波或本拍没有新结果：窗口结束就换下一个角度。 */
            scan_advance(now);
        }
        break;
    case SERVO_SCAN_RETURN:
        /* 回程可能是一次 180° 大角度移动，给两倍稳定时间再交还控制。 */
        if (now - s_scan_tick >= (2u * SERVO_SETTLE_MS) / CONTROL_PERIOD_MS) {
            s_scan_state = SERVO_SCAN_IDLE;
            s_scan_done = 1;
        }
        break;
    default:
        s_scan_state = SERVO_SCAN_IDLE;
        break;
    }
}

#else /* SERVO_ENABLE == 0 */

void servo_init(void) { }
void servo_set_angle(uint8_t deg) { (void)deg; }
uint8_t servo_get_angle(void) { return 0; }
void servo_scan_request(void) { }
uint8_t servo_scan_active(void) { return 0; }
void servo_scan_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; }
uint8_t servo_scan_take_done(void) { return 0; }
uint16_t servo_scan_min_cm(void) { return 0; }
uint8_t servo_scan_min_deg(void) { return 0; }
void servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow)
{ (void)now; (void)echo_cm; (void)allow; }
uint8_t servo_radar_active(void) { return 0; }
void servo_sweep_begin(uint32_t now) { (void)now; }
void servo_sweep_stop(uint32_t now) { (void)now; }
int16_t servo_sweep_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; return -1; }
uint8_t servo_sweep_active(void) { return 0; }
uint8_t servo_sweep_front_blocked(void) { return 0; }
uint8_t servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg)
{ (void)min_cm; (void)min_deg; return 0; }
uint8_t servo_at_front(void) { return 1; }
uint8_t servo_side_ready(void) { return 0; }
uint8_t servo_radar_take_done(void) { return 0; }
uint16_t servo_radar_min_cm(void) { return 0; }
uint8_t servo_radar_min_deg(void) { return 0; }

#endif
