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
#include "ultrasonic.h"  /* 引入ultrasonic.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

/*
 * 【超声波基础】Trig 是启动脉冲，Echo 高电平宽度是声波往返时间；
 * TIM2 每 1 us 计数一次，所以下降沿读取的计数就是微秒数；
 * 距离约等于微秒数除以 58，单位是厘米。
 */

static volatile uint16_t s_distance_cm = 0;   /* 最近一次结果 */
enum { ECHO_IDLE, ECHO_WAIT_RISE, ECHO_WAIT_FALL, ECHO_READY };  /* 按书写顺序给各阶段编号，首项默认从零开始。 */
static volatile uint8_t echo_state;  /* 跨调用保留回波状态。 */
static volatile uint16_t rise_us, pulse_us;  /* 跨调用保留上升沿微秒、脉冲微秒。 */

/*
 * volatile 告诉编译器：变量可能被中断程序异步修改，
 * 每次使用都要重新从内存读取，不能擅自缓存到寄存器。
 */

static void tim2_init(void)  /* 接口用途：设置测距用定时器。 */
{
    TIM_TimeBaseInitTypeDef tb;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    RCC_APB1PeriphClockCmd(ULTRASONIC_RCC, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */

    /* TIM2 定时器时钟 = 72MHz（APB1 预分频=2 时 ×2）：PSC=71 → 1MHz，1 tick=1µs */
    TIM_TimeBaseStructInit(&tb);  /* 配置计时与脉宽 TIM_TimeBaseStructInit。 */
    tb.TIM_Prescaler     = (SYSCLK_HZ / 1000000) - 1;   /* 71 */
    tb.TIM_CounterMode   = TIM_CounterMode_Up;  /* 设置tb.TIM_CounterMode，取值为TIM_CounterMode_Up。 */
    tb.TIM_Period        = 0xFFFF;                          /* 最大 65535µs */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;  /* 设置tb.TIM_ClockDivision，取值为TIM_CKD_DIV1。 */
    TIM_TimeBaseInit(ULTRASONIC_TIM, &tb);  /* 配置计时与脉宽 TIM_TimeBaseInit。 */
    TIM_Cmd(ULTRASONIC_TIM, ENABLE);   /* 自由运行，16位时间戳相减可跨一次回绕 */
}

void ultrasonic_init(void)  /* 接口用途：设置测距引脚、微秒计时器与外部中断。 */
{
    GPIO_InitTypeDef   g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    EXTI_InitTypeDef   exti;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */

    /* Trig 输出推挽 */
    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Pin  = TRIG_PIN;  /* 设置待配置引脚，取值为TRIG_PIN。 */
    g.GPIO_Mode = GPIO_Mode_Out_PP;  /* 设置引脚输入输出模式，取值为GPIO_Mode_Out_PP。 */
    g.GPIO_Speed = GPIO_Speed_2MHz;  /* 设置输出驱动速率，取值为GPIO_Speed_2MHz。 */
    GPIO_Init(TRIG_PORT, &g);  /* 应用引脚配置。 */
    GPIO_ResetBits(TRIG_PORT, TRIG_PIN);  /* 将指定引脚拉低。 */

    /* PC14 不是 5V 容忍脚，HC-SR04 Echo 必须先分压到 3.3V。 */
    g.GPIO_Pin  = ECHO_PIN;  /* 设置待配置引脚，取值为ECHO_PIN。 */
    g.GPIO_Mode = GPIO_Mode_IPD;  /* 设置引脚输入输出模式，取值为GPIO_Mode_IPD。 */
    GPIO_Init(ECHO_PORT, &g);  /* 应用引脚配置。 */

    /* Echo → EXTI14，双边沿触发 */
    GPIO_EXTILineConfig(ECHO_EXTI_PORT_SRC, ECHO_EXTI_PIN_SRC);  /* 调用 GPIO_EXTILineConfig。 */
    EXTI_StructInit(&exti);  /* 配置外部中断 EXTI_StructInit。 */
    exti.EXTI_Line    = ECHO_EXTI_LINE;  /* 设置exti.EXTI_Line，取值为ECHO_EXTI_LINE。 */
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;  /* 设置exti.EXTI_Mode，取值为EXTI_Mode_Interrupt。 */
    exti.EXTI_Trigger = EXTI_Trigger_Rising_Falling;  /* 设置exti.EXTI_Trigger，取值为EXTI_Trigger_Rising_Falling。 */
    exti.EXTI_LineCmd = ENABLE;  /* 设置exti.EXTI_LineCmd，取值为ENABLE。 */
    EXTI_Init(&exti);  /* 配置外部中断 EXTI_Init。 */

    tim2_init();  /* 设置测距用定时器。 */
    /* NVIC */
    NVIC_InitTypeDef nv;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    nv.NVIC_IRQChannel = ECHO_EXTI_IRQn;  /* 设置中断通道，取值为ECHO_EXTI_IRQn。 */
    nv.NVIC_IRQChannelPreemptionPriority = 1;  /* 将抢占优先级置为1。 */
    nv.NVIC_IRQChannelSubPriority = 1;  /* 将同级响应顺序置为1。 */
    nv.NVIC_IRQChannelCmd = ENABLE;  /* 设置中断使能开关，取值为ENABLE。 */
    NVIC_Init(&nv);  /* 应用中断通道与优先级。 */

}

void ultrasonic_trigger(void)  /* 接口用途：发出测距触发脉冲。 */
{
    /* HC-SR04 要求 Trig 至少保持高电平 10 us。 */
    uint16_t start;  /* 声明起点。 */
    echo_state = ECHO_WAIT_RISE;  /* 设置回波状态，取值为ECHO_WAIT_RISE。 */
    GPIO_SetBits(TRIG_PORT, TRIG_PIN);  /* 将指定引脚置高。 */
    start = TIM_GetCounter(ULTRASONIC_TIM);  /* 取得当前计时器读数，写入起点。 */
    while ((uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - start) < 12u) {}  /* 条件为真就重复，条件失效后退出循环。 */
    GPIO_ResetBits(TRIG_PORT, TRIG_PIN);  /* 将指定引脚拉低。 */
}

/* 每次触发只交付一个结果。超时清零，避免把同一个近回波重复计算。 */
int16_t ultrasonic_poll(uint32_t tick)  /* 接口用途：取出新回波或启动下一次测距。 */
{
    static uint32_t trigger_tick;  /* 跨调用保留触发时刻。 */
    int16_t result = -1;  /* 计算并保存result。 */
    if (echo_state == ECHO_READY) {  /* 回波状态等于ECHO_READY时。 */
        uint16_t width = pulse_us;  /* 设置宽度，取值为脉冲微秒。 */
        /* Echo 的高电平覆盖声波往返时间。
         * 约 58 微秒对应单程 1 厘米；
         * 例如 580 微秒得到 10 厘米。
         * 0 表示本次无有效距离，-1 表示本拍没有新结果，两者在避障里用途不同。 */
        s_distance_cm = (width >= 116u && width <= 23200u) ? width / 58u : 0u;  /* 按条件选择两个候选值之一，写入距离厘米。 */
        echo_state = ECHO_IDLE;  /* 设置回波状态，取值为ECHO_IDLE。 */
        result = (int16_t)s_distance_cm;  /* 计算并保存result。 */
    } else if (echo_state != ECHO_IDLE && tick - trigger_tick >= 40u / CONTROL_PERIOD_MS) {  /* 前面分支未命中，所列条件同时成立时。 */
        echo_state = ECHO_IDLE;  /* 设置回波状态，取值为ECHO_IDLE。 */
        s_distance_cm = 0;  /* 清零或复位距离厘米。 */
        result = 0;  /* 清零或复位result。 */
    }
    if (tick - trigger_tick >= 70u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
        trigger_tick = tick;  /* 设置触发时刻，取值为节拍编号。 */
        ultrasonic_trigger();  /* 发出测距触发脉冲。 */
    }
    return result;  /* 返回result。 */
}

uint16_t ultrasonic_get_distance_cm(void)  /* 接口用途：取最近的测距结果，单位厘米。 */
{
    return s_distance_cm;  /* 返回距离厘米。 */
}

void ultrasonic_echo_exti_handler(void)  /* 接口用途：记录回波边沿并换算距离。 */
{
    if (EXTI_GetITStatus(ECHO_EXTI_LINE) == RESET) return;  /* 求出判断式，非零才执行分支，结束本次调用，控制权交还调用者。 */
    EXTI_ClearITPendingBit(ECHO_EXTI_LINE);  /* 配置外部中断 EXTI_ClearITPendingBit。 */

    if (GPIO_ReadInputDataBit(ECHO_PORT, ECHO_PIN) == Bit_SET) {  /* 求出判断式，非零才执行分支。 */
        if (echo_state == ECHO_WAIT_RISE) {  /* 回波状态等于ECHO_WAIT_RISE时。 */
            rise_us = TIM_GetCounter(ULTRASONIC_TIM);  /* 取得当前计时器读数，写入上升沿微秒。 */
            echo_state = ECHO_WAIT_FALL;  /* 设置回波状态，取值为ECHO_WAIT_FALL。 */
        }
    } else if (echo_state == ECHO_WAIT_FALL) {  /* 前面分支未命中，回波状态等于ECHO_WAIT_FALL时。 */
        /* TIM 计数每微秒加 1。
         * 用下降沿时刻减去上升沿时刻得到高电平宽度；
         * 转回 uint16_t 后，计数器在这次短测量中跨越一次最大值也能求差。 */
        pulse_us = (uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - rise_us);  /* 计算并保存脉冲微秒。 */
        echo_state = ECHO_READY;  /* 设置回波状态，取值为ECHO_READY。 */
    }
}

/* ============================= SG90 舵机 / 云台扫描 =============================
 * 舵机信号接 PA6（TIM3_CH1），50 Hz、0.5~2.5 ms 对应 0~180°。
 * 扫描为非阻塞状态机：每 10 ms 控制拍推进一步，超声波仍由 ultrasonic_poll
 * 按 70 ms 周期触发；舵机停稳后再取该角度的距离。
 * 扫描只在停车状态使用（上电起步前、终点/故障后，或 STOP 时手动 SCAN）。
 */
#if SERVO_ENABLE  /* 编译时选择对应实现。 */

enum { SERVO_SCAN_IDLE, SERVO_SCAN_SETTLE, SERVO_SCAN_MEASURE, SERVO_SCAN_RETURN };  /* 按书写顺序给各阶段编号，首项默认从零开始。 */
enum { SERVO_RADAR_IDLE, SERVO_RADAR_SETTLE, SERVO_RADAR_MEASURE, SERVO_RADAR_RETURN };  /* 按书写顺序给各阶段编号，首项默认从零开始。 */

static uint8_t  s_servo_angle;  /* 跨调用保留s_servo_angle。 */
static uint8_t  s_scan_state;  /* 跨调用保留扫描状态。 */
static uint8_t  s_scan_angle;  /* 跨调用保留扫描角度。 */
static uint8_t  s_scan_request;  /* 跨调用保留s_scan_request。 */
static uint8_t  s_scan_done;  /* 跨调用保留扫描完成标志。 */
static uint16_t s_scan_min_cm;  /* 跨调用保留扫描最小厘米。 */
static uint8_t  s_scan_min_deg;  /* 跨调用保留扫描最小角度。 */
static uint32_t s_scan_tick;  /* 跨调用保留扫描时刻。 */
static int8_t   s_scan_dir;    /* +1 递增，-1 递减 */
static uint8_t  s_scan_steps;  /* 起点测完后还需要移动的步数 */
static uint8_t  s_radar_state;  /* 跨调用保留侧向测距状态。 */
#if SERVO_RADAR_ENABLE  /* 编译时选择对应实现。 */
static uint32_t s_radar_tick;  /* 跨调用保留侧向测距时刻。 */
static uint32_t s_radar_next;  /* 跨调用保留侧向测距下一。 */
#endif  /* 结束条件编译范围。 */
/* 手动/避障切角后的稳定窗口：期间正前测距不可信，主程序不能把 echo
 * 当作前方障碍距离。 */
static uint8_t  s_move_wait;  /* 跨调用保留s_move_wait。 */
static uint32_t s_move_tick;  /* 跨调用保留s_move_tick。 */
static uint16_t s_radar_min_cm;  /* 跨调用保留侧向测距最小厘米。 */
static uint8_t  s_radar_min_deg;  /* 跨调用保留侧向测距最小角度。 */
static uint8_t  s_radar_done;  /* 跨调用保留侧向测距完成标志。 */

/* 绕障扫掠：正前 ↔ 右侧 连续慢扫。 */
enum { SERVO_SWEEP_IDLE, SERVO_SWEEP_SETTLE, SERVO_SWEEP_MEASURE, SERVO_SWEEP_RECHECK };  /* 按书写顺序给各阶段编号，首项默认从零开始。 */
static uint8_t  s_sweep_state;  /* 跨调用保留扫掠状态。 */
static uint8_t  s_sweep_angle;  /* 跨调用保留扫掠角度。 */
static int8_t   s_sweep_dir;  /* 跨调用保留扫掠方向。 */
static uint32_t s_sweep_tick;  /* 跨调用保留扫掠时刻。 */
static uint16_t s_sweep_min_cm;  /* 跨调用保留扫掠最小厘米。 */
static uint8_t  s_sweep_min_deg;  /* 跨调用保留扫掠最小角度。 */
static uint8_t  s_sweep_side_missing;  /* 跨调用保留s_sweep_side_missing。 */
static uint8_t  s_sweep_cycle_done;  /* 跨调用保留s_sweep_cycle_done。 */
static int16_t  s_sweep_cycle_min_cm;  /* 跨调用保留s_sweep_cycle_min_cm。 */
static uint8_t  s_sweep_cycle_deg;  /* 跨调用保留s_sweep_cycle_deg。 */
static uint8_t  s_sweep_front_blocked;  /* 跨调用保留s_sweep_front_blocked。 */

/* 逻辑角度 → 0.5~2.5 ms 比较值；SERVO_MIRROR=1 时方向翻转。 */
static void servo_pulse(uint8_t deg)  /* 接口用途：把角度换算成定时器比较值。 */
{
    uint32_t pulse;  /* 声明脉冲。 */
    if (deg > 180u) deg = 180u;  /* 舵机角度超过180u时，设置舵机角度，取值为180u。 */
    s_servo_angle = deg;  /* 设置s_servo_angle，取值为舵机角度。 */
#if SERVO_MIRROR  /* 编译时选择对应实现。 */
    pulse = SERVO_PULSE_MAX_US -
            (uint32_t)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) * deg / 180u;  /* 计算并保存脉冲。 */
#else  /* 编译另一种配置。 */
    pulse = SERVO_PULSE_MIN_US +
            (uint32_t)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) * deg / 180u;  /* 计算并保存脉冲。 */
#endif  /* 结束条件编译范围。 */
    /* SPL 最终写 TIM3_CCR1。计数频率 1 MHz，此处 1500 代表 1.5 ms 高电平，ARR 决定的 20 ms 周期独立。 */
    TIM_SetCompare1(SERVO_TIM, (uint16_t)pulse);  /* 配置计时与脉宽 TIM_SetCompare1。 */
}

/* 初始化阶段的短延时：此时 SysTick 还没开始，用 TIM2 的 1 µs 计数，
 * 逐毫秒比较，避免 16 位计数一次跨越过长的毫秒数。只在自检使用。 */
#if SERVO_BOOT_TEST  /* 编译时选择对应实现。 */
static void servo_delay_ms(uint16_t ms)  /* 接口用途：控制舵机 servo_delay_ms。 */
{
    while (ms--) {  /* 条件为真就重复，条件失效后退出循环。 */
        uint16_t start = TIM_GetCounter(ULTRASONIC_TIM);  /* 取得当前计时器读数，写入起点。 */
        uint32_t guard = 0;  /* 清零或复位保护标志。 */
        while ((uint16_t)(TIM_GetCounter(ULTRASONIC_TIM) - start) < 1000u) {  /* 条件为真就重复，条件失效后退出循环。 */
            /* TIM2 若没在计数（初始化失败），最多等到上限就放行，不能卡住启动。 */
            if (++guard > 200000ul) return;  /* 求出判断式，非零才执行分支，结束本次调用，控制权交还调用者。 */
        }
    }
}
#endif  /* 结束条件编译范围。 */

void servo_init(void)  /* 接口用途：配置舵机PWM并执行上电动作。 */
{
    GPIO_InitTypeDef      g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    TIM_TimeBaseInitTypeDef tb;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    TIM_OCInitTypeDef     oc;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    RCC_APB1PeriphClockCmd(SERVO_RCC, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */

    /* PA6 复用推挽输出，默认映射就是 TIM3_CH1，不需要 AFIO 重映射。 */
    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Pin   = SERVO_PIN;  /* 设置待配置引脚，取值为SERVO_PIN。 */
    g.GPIO_Mode  = GPIO_Mode_AF_PP;  /* 设置引脚输入输出模式，取值为GPIO_Mode_AF_PP。 */
    g.GPIO_Speed = GPIO_Speed_50MHz;  /* 设置输出驱动速率，取值为GPIO_Speed_50MHz。 */
    GPIO_Init(SERVO_PORT, &g);  /* 应用引脚配置。 */

    /* 定时器时钟 72 MHz：PSC=71 → 1 MHz，ARR=19999 → 20 ms（50 Hz）。 */
    TIM_TimeBaseStructInit(&tb);  /* 配置计时与脉宽 TIM_TimeBaseStructInit。 */
    tb.TIM_Prescaler     = (SYSCLK_HZ / 1000000) - 1;  /* 计算并保存时钟预分频寄存器。 */
    tb.TIM_Period        = SERVO_PERIOD_US - 1u;  /* 计算并保存计数器重装值。 */
    tb.TIM_CounterMode   = TIM_CounterMode_Up;  /* 设置tb.TIM_CounterMode，取值为TIM_CounterMode_Up。 */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;  /* 设置tb.TIM_ClockDivision，取值为TIM_CKD_DIV1。 */
    TIM_TimeBaseInit(SERVO_TIM, &tb);  /* 配置计时与脉宽 TIM_TimeBaseInit。 */

    TIM_OCStructInit(&oc);  /* 配置计时与脉宽 TIM_OCStructInit。 */
    oc.TIM_OCMode      = TIM_OCMode_PWM1;  /* 设置oc.TIM_OCMode，取值为TIM_OCMode_PWM1。 */
    oc.TIM_OutputState = TIM_OutputState_Enable;  /* 设置oc.TIM_OutputState，取值为TIM_OutputState_Enable。 */
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;  /* 设置oc.TIM_OCPolarity，取值为TIM_OCPolarity_High。 */
    oc.TIM_Pulse       = SERVO_PULSE_MIN_US;  /* 设置脉冲比较值，取值为SERVO_PULSE_MIN_US。 */
    TIM_OC1Init(SERVO_TIM, &oc);  /* 配置计时与脉宽 TIM_OC1Init。 */
    TIM_OC1PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable);  /* 配置计时与脉宽 TIM_OC1PreloadConfig。 */
    TIM_ARRPreloadConfig(SERVO_TIM, ENABLE);  /* 配置计时与脉宽 TIM_ARRPreloadConfig。 */


    s_scan_state = SERVO_SCAN_IDLE;  /* 设置扫描状态，取值为SERVO_SCAN_IDLE。 */
    s_scan_request = 0;  /* 清零或复位s_scan_request。 */
    s_scan_done = 0;  /* 清零或复位扫描完成标志。 */
    s_radar_state = SERVO_RADAR_IDLE;  /* 设置侧向测距状态，取值为SERVO_RADAR_IDLE。 */
#if SERVO_RADAR_ENABLE  /* 编译时选择对应实现。 */
    s_radar_next = 0;  /* 清零或复位侧向测距下一。 */
#endif  /* 结束条件编译范围。 */
    s_radar_done = 0;  /* 清零或复位侧向测距完成标志。 */
    s_move_wait = 0;  /* 清零或复位s_move_wait。 */
    s_move_tick = 0;  /* 清零或复位s_move_tick。 */
    /* 启动前将正前脉宽装入活动寄存器，首个周期也不输出端点脉冲。 */
    servo_pulse(SERVO_FRONT_DEG);  /* 把角度换算成定时器比较值。 */
    TIM_GenerateEvent(SERVO_TIM, TIM_EventSource_Update);  /* 配置计时与脉宽 TIM_GenerateEvent。 */
    TIM_Cmd(SERVO_TIM, ENABLE);  /* 配置计时与脉宽 TIM_Cmd。 */
#if SERVO_BOOT_TEST  /* 编译时选择对应实现。 */
    /* 上电自检：正前 → 右侧 → 正前。看到这一下说明 TIM3_CH1 的脉宽、
     * 舵机供电和共地都通；看不到时先查这三项，不要先怀疑避障状态机。 */
    servo_delay_ms(300);  /* 控制舵机 servo_delay_ms。 */
    servo_pulse(SERVO_AVOID_LOOK_DEG);  /* 把角度换算成定时器比较值。 */
    servo_delay_ms(450);  /* 控制舵机 servo_delay_ms。 */
    servo_pulse(SERVO_FRONT_DEG);  /* 把角度换算成定时器比较值。 */
    servo_delay_ms(300);  /* 控制舵机 servo_delay_ms。 */
#endif  /* 结束条件编译范围。 */
}

void servo_set_angle(uint8_t deg)  /* 接口用途：设置舵机目标角。 */
{
    /* 手动指定角度时终止正在进行的扫描/雷达，避免多个状态互相抢舵机。 */
    s_scan_state = SERVO_SCAN_IDLE;  /* 设置扫描状态，取值为SERVO_SCAN_IDLE。 */
    s_scan_request = 0;  /* 清零或复位s_scan_request。 */
    s_radar_state = SERVO_RADAR_IDLE;  /* 设置侧向测距状态，取值为SERVO_RADAR_IDLE。 */
    s_sweep_state = SERVO_SWEEP_IDLE;  /* 设置扫掠状态，取值为SERVO_SWEEP_IDLE。 */
#if SERVO_RADAR_ENABLE  /* 编译时选择对应实现。 */
    s_radar_next = 0;  /* 清零或复位侧向测距下一。 */
#endif  /* 结束条件编译范围。 */
    if (deg > 180u) deg = 180u;  /* 舵机角度超过180u时，设置舵机角度，取值为180u。 */
    if (deg != s_servo_angle) {  /* 舵机角度不等于s_servo_angle时。 */
        servo_pulse(deg);  /* 把角度换算成定时器比较值。 */
        s_move_wait = 1;  /* 将s_move_wait置为1。 */
        s_move_tick = 0;  /* 清零或复位s_move_tick。 */
    }
}

uint8_t servo_get_angle(void)  /* 接口用途：控制舵机 servo_get_angle。 */
{
    return s_servo_angle;  /* 返回s_servo_angle。 */
}

void servo_scan_request(void)  /* 接口用途：控制舵机 servo_scan_request。 */
{
    if (s_scan_state == SERVO_SCAN_IDLE) s_scan_request = 1;  /* 扫描状态等于SERVO_SCAN_IDLE时，将s_scan_request置为1。 */
}

uint8_t servo_scan_active(void)  /* 接口用途：控制舵机 servo_scan_active。 */
{
    return s_scan_state != SERVO_SCAN_IDLE;  /* 非空闲表示扫描尚未完成。 */
}

uint8_t servo_scan_take_done(void)  /* 接口用途：控制舵机 servo_scan_take_done。 */
{
    uint8_t done = s_scan_done;  /* 设置完成标志，取值为扫描完成标志。 */
    s_scan_done = 0;  /* 清零或复位扫描完成标志。 */
    return done;  /* 返回完成标志。 */
}

uint16_t servo_scan_min_cm(void)  /* 接口用途：控制舵机 servo_scan_min_cm。 */
{
    return s_scan_min_cm;  /* 返回扫描最小厘米。 */
}

uint8_t servo_scan_min_deg(void)  /* 接口用途：控制舵机 servo_scan_min_deg。 */
{
    return s_scan_min_deg;  /* 返回扫描最小角度。 */
}

/* 传感器是否还在正前，且没有任何扫描/雷达在动它。
 * 只有为 1 时，主程序才把超声波结果当作前方距离使用。 */
uint8_t servo_at_front(void)  /* 接口用途：控制舵机 servo_at_front。 */
{
    return (uint8_t)(s_servo_angle == SERVO_FRONT_DEG &&
                     s_scan_state == SERVO_SCAN_IDLE &&
                     s_radar_state == SERVO_RADAR_IDLE &&
                     s_sweep_state == SERVO_SWEEP_IDLE &&
                     !s_move_wait);
}

uint8_t servo_radar_active(void)  /* 接口用途：控制舵机 servo_radar_active。 */
{
    return (uint8_t)(s_radar_state != SERVO_RADAR_IDLE);  /* 按接口类型返回(s_radar_state != SERVO_RADAR_IDLE)。 */
}

uint8_t servo_side_ready(void)  /* 接口用途：控制舵机 servo_side_ready。 */
{
    return (uint8_t)(s_servo_angle == SERVO_AVOID_LOOK_DEG &&
                     !s_move_wait &&
                     s_scan_state == SERVO_SCAN_IDLE &&
                     s_radar_state == SERVO_RADAR_IDLE &&
                     s_sweep_state == SERVO_SWEEP_IDLE);
}

uint8_t servo_radar_take_done(void)  /* 接口用途：控制舵机 servo_radar_take_done。 */
{
    uint8_t done = s_radar_done;  /* 设置完成标志，取值为侧向测距完成标志。 */
    s_radar_done = 0;  /* 清零或复位侧向测距完成标志。 */
    return done;  /* 返回完成标志。 */
}

uint16_t servo_radar_min_cm(void)  /* 接口用途：控制舵机 servo_radar_min_cm。 */
{
    return s_radar_min_cm;  /* 返回侧向测距最小厘米。 */
}

uint8_t servo_radar_min_deg(void)  /* 接口用途：控制舵机 servo_radar_min_deg。 */
{
    return s_radar_min_deg;  /* 返回侧向测距最小角度。 */
}

void servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow)  /* 接口用途：控制舵机 servo_radar_step。 */
{
#if SERVO_RADAR_ENABLE  /* 编译时选择对应实现。 */
    if (s_radar_state == SERVO_RADAR_IDLE) {  /* 侧向测距状态等于SERVO_RADAR_IDLE时。 */
        if (!allow) return;  /* allow为零时，结束本次调用，控制权交还调用者。 */
        if (s_radar_next == 0u) {  /* 侧向测距下一等于0u时。 */
            /* 第一次允许时先等一个周期，避免刚上电就转走正前。 */
            s_radar_next = now + SERVO_RADAR_PERIOD_MS / CONTROL_PERIOD_MS;  /* 计算并保存侧向测距下一。 */
            return;  /* 结束本次调用，控制权交还调用者。 */
        }
        if ((int32_t)(now - s_radar_next) < 0) return;  /* 检查经过的节拍是否满足时间限制，结束本次调用，控制权交还调用者。 */
        if (s_scan_state != SERVO_SCAN_IDLE) return;  /* 扫描状态不等于SERVO_SCAN_IDLE时，结束本次调用，控制权交还调用者。 */
        s_radar_min_cm = 0;  /* 清零或复位侧向测距最小厘米。 */
        s_radar_min_deg = SERVO_RADAR_ANGLE_DEG;  /* 设置侧向测距最小角度，取值为SERVO_RADAR_ANGLE_DEG。 */
        s_radar_done = 0;  /* 清零或复位侧向测距完成标志。 */
        servo_pulse(SERVO_RADAR_ANGLE_DEG);  /* 把角度换算成定时器比较值。 */
        s_radar_state = SERVO_RADAR_SETTLE;  /* 设置侧向测距状态，取值为SERVO_RADAR_SETTLE。 */
        s_radar_tick = now;  /* 设置侧向测距时刻，取值为当前控制拍。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }

    /* 前方不再安全（进入避障/近障碍/离开循迹）时立即回正，
     * 不等本次右看测完。 */
    if (!allow && s_radar_state != SERVO_RADAR_RETURN) {  /* 所列条件同时成立时。 */
        servo_pulse(SERVO_FRONT_DEG);  /* 把角度换算成定时器比较值。 */
        s_radar_state = SERVO_RADAR_RETURN;  /* 设置侧向测距状态，取值为SERVO_RADAR_RETURN。 */
        s_radar_tick = now;  /* 设置侧向测距时刻，取值为当前控制拍。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }

    switch (s_radar_state) {  /* 按当前值分派到对应的 case 分支。 */
    case SERVO_RADAR_SETTLE:  /* 处理SERVO_RADAR_SETTLE。 */
        if (now - s_radar_tick >= SERVO_RADAR_SETTLE_MS / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            s_radar_state = SERVO_RADAR_MEASURE;  /* 设置侧向测距状态，取值为SERVO_RADAR_MEASURE。 */
            s_radar_tick = now;  /* 设置侧向测距时刻，取值为当前控制拍。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case SERVO_RADAR_MEASURE:  /* 处理SERVO_RADAR_MEASURE。 */
        if (echo_cm > 0) {  /* 本次测距厘米数超过0时。 */
            s_radar_min_cm = (uint16_t)echo_cm;  /* 计算并保存侧向测距最小厘米。 */
            s_radar_min_deg = SERVO_RADAR_ANGLE_DEG;  /* 设置侧向测距最小角度，取值为SERVO_RADAR_ANGLE_DEG。 */
            servo_pulse(SERVO_FRONT_DEG);  /* 把角度换算成定时器比较值。 */
            s_radar_state = SERVO_RADAR_RETURN;  /* 设置侧向测距状态，取值为SERVO_RADAR_RETURN。 */
            s_radar_tick = now;  /* 设置侧向测距时刻，取值为当前控制拍。 */
        } else if (now - s_radar_tick >= SERVO_RADAR_MEASURE_MS / CONTROL_PERIOD_MS) {  /* 前面分支未命中，检查经过的节拍是否满足时间限制。 */
            /* 无回波也算一次结果：该方向为空。 */
            s_radar_min_cm = 0;  /* 清零或复位侧向测距最小厘米。 */
            s_radar_min_deg = SERVO_RADAR_ANGLE_DEG;  /* 设置侧向测距最小角度，取值为SERVO_RADAR_ANGLE_DEG。 */
            servo_pulse(SERVO_FRONT_DEG);  /* 把角度换算成定时器比较值。 */
            s_radar_state = SERVO_RADAR_RETURN;  /* 设置侧向测距状态，取值为SERVO_RADAR_RETURN。 */
            s_radar_tick = now;  /* 设置侧向测距时刻，取值为当前控制拍。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case SERVO_RADAR_RETURN:  /* 处理SERVO_RADAR_RETURN。 */
        if (now - s_radar_tick >= SERVO_RADAR_SETTLE_MS / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            s_radar_state = SERVO_RADAR_IDLE;  /* 设置侧向测距状态，取值为SERVO_RADAR_IDLE。 */
            s_radar_done = 1;  /* 将侧向测距完成标志置为1。 */
            s_radar_next = now + SERVO_RADAR_PERIOD_MS / CONTROL_PERIOD_MS;  /* 计算并保存侧向测距下一。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    default:  /* 处理未列出的取值。 */
        s_radar_state = SERVO_RADAR_IDLE;  /* 设置侧向测距状态，取值为SERVO_RADAR_IDLE。 */
        break;  /* 退出本层循环或选择结构。 */
    }
#else  /* 编译另一种配置。 */
    (void)now;  /* 显式忽略该值，保留同一调用接口。 */
    (void)echo_cm;  /* 显式忽略该值，保留同一调用接口。 */
    (void)allow;  /* 显式忽略该值，保留同一调用接口。 */
#endif  /* 结束条件编译范围。 */
}

void servo_sweep_begin(uint32_t now)  /* 接口用途：启动右侧扫描。 */
{
#if SERVO_AVOID_LOOK_ENABLE  /* 编译时选择对应实现。 */
    /* S4切入S5时继续当前扫程，保留已采样的距离和正前制动标志。 */
    if (s_sweep_state != SERVO_SWEEP_IDLE) return;  /* 扫掠状态不等于SERVO_SWEEP_IDLE时，结束本次调用，控制权交还调用者。 */
    /* 扫掠和停车扫描/雷达共用舵机，开始扫掠时终止其它模式。 */
    s_scan_state = SERVO_SCAN_IDLE;  /* 设置扫描状态，取值为SERVO_SCAN_IDLE。 */
    s_scan_request = 0;  /* 清零或复位s_scan_request。 */
    s_radar_state = SERVO_RADAR_IDLE;  /* 设置侧向测距状态，取值为SERVO_RADAR_IDLE。 */
#if SERVO_RADAR_ENABLE  /* 编译时选择对应实现。 */
    s_radar_next = 0;  /* 清零或复位侧向测距下一。 */
#endif  /* 结束条件编译范围。 */
    s_sweep_angle = SERVO_SWEEP_HIGH_DEG;  /* 设置扫掠角度，取值为SERVO_SWEEP_HIGH_DEG。 */
    s_sweep_dir = -1;  /* 计算并保存扫掠方向。 */
    servo_pulse(s_sweep_angle);  /* 把角度换算成定时器比较值。 */
    s_sweep_state = SERVO_SWEEP_SETTLE;  /* 设置扫掠状态，取值为SERVO_SWEEP_SETTLE。 */
    s_sweep_tick = now;  /* 设置扫掠时刻，取值为当前控制拍。 */
    s_sweep_min_cm = 0;  /* 清零或复位扫掠最小厘米。 */
    s_sweep_min_deg = 0;  /* 清零或复位扫掠最小角度。 */
    s_sweep_side_missing = 0;  /* 清零或复位s_sweep_side_missing。 */
    s_sweep_cycle_done = 0;  /* 清零或复位s_sweep_cycle_done。 */
    s_sweep_cycle_min_cm = 0;  /* 清零或复位s_sweep_cycle_min_cm。 */
    s_sweep_cycle_deg = 0;  /* 清零或复位s_sweep_cycle_deg。 */
    s_sweep_front_blocked = 0;  /* 清零或复位s_sweep_front_blocked。 */
#else  /* 编译另一种配置。 */
    (void)now;  /* 显式忽略该值，保留同一调用接口。 */
    servo_set_angle(SERVO_FRONT_DEG);  /* 设置舵机目标角。 */
#endif  /* 结束条件编译范围。 */
}

void servo_sweep_stop(uint32_t now)  /* 接口用途：停止侧扫并让探头回正。 */
{
    s_sweep_state = SERVO_SWEEP_IDLE;  /* 设置扫掠状态，取值为SERVO_SWEEP_IDLE。 */
    s_sweep_front_blocked = 0;  /* 清零或复位s_sweep_front_blocked。 */
    servo_set_angle(SERVO_FRONT_DEG);  /* 设置舵机目标角。 */
    (void)now;  /* 显式忽略该值，保留同一调用接口。 */
}

uint8_t servo_sweep_active(void)  /* 接口用途：控制舵机 servo_sweep_active。 */
{
    return (uint8_t)(s_sweep_state != SERVO_SWEEP_IDLE);  /* 按接口类型返回(s_sweep_state != SERVO_SWEEP_IDLE)。 */
}

uint8_t servo_sweep_checking(void)
{
    return s_sweep_state == SERVO_SWEEP_RECHECK && !s_sweep_front_blocked;
}

uint8_t servo_sweep_front_blocked(void)  /* 接口用途：控制舵机 servo_sweep_front_blocked。 */
{
    return s_sweep_front_blocked;  /* 返回s_sweep_front_blocked。 */
}


uint8_t servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg)  /* 接口用途：控制舵机 servo_sweep_take_cycle。 */
{
    if (!s_sweep_cycle_done) return 0;  /* s_sweep_cycle_done为零时，返回0。 */
    *min_cm = s_sweep_cycle_min_cm;  /* 设置最小厘米，取值为s_sweep_cycle_min_cm。 */
    *min_deg = s_sweep_cycle_deg;  /* 设置最小角度，取值为s_sweep_cycle_deg。 */
    s_sweep_cycle_done = 0;  /* 清零或复位s_sweep_cycle_done。 */
    return 1;  /* 返回1。 */
}

static void sweep_advance(uint32_t now)  /* 接口用途：切换侧扫角度或结束本轮扫描。 */
{
    int16_t next = (int16_t)s_sweep_angle +
                   (int16_t)s_sweep_dir * (int16_t)SERVO_SWEEP_STEP_DEG;  /* 计算并保存下一索引或候选值。 */
    /* 先夹到边界，让最低/最高角也真正停一拍测量；到边界后
     * 下一拍才发布本趟并反向，避免直接跨过右侧端点。 */
    if (next < (int16_t)SERVO_SWEEP_LOW_DEG) next = (int16_t)SERVO_SWEEP_LOW_DEG;  /* 求出判断式，非零才执行分支，计算并保存下一索引或候选值。 */
    if (next > (int16_t)SERVO_SWEEP_HIGH_DEG) next = (int16_t)SERVO_SWEEP_HIGH_DEG;  /* 求出判断式，非零才执行分支，计算并保存下一索引或候选值。 */
    if (next == (int16_t)s_sweep_angle) {  /* 求出判断式，非零才执行分支。 */
        /* 一整趟扫完：发布该趟最近距离，反向继续扫。 */
        /* 明确的近障优先；判净空要求本趟侧区采样均有正距离。 */
        s_sweep_cycle_min_cm = (s_sweep_side_missing && s_sweep_min_cm > AVOID_SIDE_PRESENT_CM)  /* 计算并保存s_sweep_cycle_min_cm。 */
                             ? 0 : (int16_t)s_sweep_min_cm;  /* 选择零值或本轮最小测距结果。 */
        s_sweep_cycle_deg = s_sweep_min_deg;  /* 设置s_sweep_cycle_deg，取值为扫掠最小角度。 */
        s_sweep_cycle_done = 1;  /* 将s_sweep_cycle_done置为1。 */
        s_sweep_side_missing = 0;  /* 清零或复位s_sweep_side_missing。 */
        s_sweep_min_cm = 0;  /* 清零或复位扫掠最小厘米。 */
        s_sweep_min_deg = 0;  /* 清零或复位扫掠最小角度。 */
        s_sweep_dir = (int8_t)-s_sweep_dir;  /* 计算并保存扫掠方向。 */
        next = (int16_t)s_sweep_angle +
               (int16_t)s_sweep_dir * (int16_t)SERVO_SWEEP_STEP_DEG;  /* 计算并保存下一索引或候选值。 */
        if (next < (int16_t)SERVO_SWEEP_LOW_DEG) next = (int16_t)SERVO_SWEEP_LOW_DEG;  /* 求出判断式，非零才执行分支，计算并保存下一索引或候选值。 */
        if (next > (int16_t)SERVO_SWEEP_HIGH_DEG) next = (int16_t)SERVO_SWEEP_HIGH_DEG;  /* 求出判断式，非零才执行分支，计算并保存下一索引或候选值。 */
    }
    s_sweep_angle = (uint8_t)next;  /* 计算并保存扫掠角度。 */
    servo_pulse(s_sweep_angle);  /* 把角度换算成定时器比较值。 */
    s_sweep_state = SERVO_SWEEP_SETTLE;  /* 设置扫掠状态，取值为SERVO_SWEEP_SETTLE。 */
    s_sweep_tick = now;  /* 设置扫掠时刻，取值为当前控制拍。 */
}

int16_t servo_sweep_step(uint32_t now, int16_t echo_cm)  /* 接口用途：处理当前回波并推进侧扫。 */
{
    /* 只有舵机稳定且指向侧区时才返回本拍结果。-1等待，0无回波。 */
    int16_t side = -1;  /* 计算并保存侧向。 */
    if (s_sweep_state == SERVO_SWEEP_IDLE) return -1;  /* 扫掠状态等于SERVO_SWEEP_IDLE时，返回负值提示本次没有可用的扫描结果。 */

    switch (s_sweep_state) {  /* 按当前值分派到对应的 case 分支。 */
    case SERVO_SWEEP_SETTLE:  /* 处理SERVO_SWEEP_SETTLE。 */
        if (now - s_sweep_tick >= SERVO_SWEEP_SETTLE_MS / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            s_sweep_state = SERVO_SWEEP_MEASURE;  /* 设置扫掠状态，取值为SERVO_SWEEP_MEASURE。 */
            s_sweep_tick = now;  /* 设置扫掠时刻，取值为当前控制拍。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case SERVO_SWEEP_MEASURE:  /* 处理SERVO_SWEEP_MEASURE。 */
        if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG &&
            (echo_cm >= 0 || now - s_sweep_tick >= SERVO_SWEEP_MEASURE_MS / CONTROL_PERIOD_MS))  /* 所列条件同时成立时。 */
            side = echo_cm > 0 ? echo_cm : 0;  /* 设置侧向，取值为按条件选择两个候选值之一。 */
        /* 侧区其他角度只能报告近障；一次右扫只在最低角确认净空。 */
        if (s_sweep_angle != SERVO_SWEEP_LOW_DEG &&
            (side == 0 || side > (int16_t)AVOID_SIDE_PRESENT_CM)) side = -1;  /* 所列条件同时成立时，计算并保存侧向。 */
        if (echo_cm >= 0) {  /* 本次测距厘米数达到或超过0时。 */
            if (echo_cm > 0) {  /* 本次测距厘米数超过0时。 */
                /* 正前一次近障就要求车轮停住。舵机不再向右扫，
                 * 保持正前方复测，防止把右侧距离当作前方净空。 */
                if (s_sweep_angle + AVOID_SWEEP_FRONT_MARGIN_DEG >= SERVO_SWEEP_HIGH_DEG &&
                    echo_cm <= (int16_t)OBSTACLE_BRAKE_CM) {
                    s_sweep_angle = SERVO_SWEEP_HIGH_DEG;
                    servo_pulse(s_sweep_angle);
                    s_sweep_state = SERVO_SWEEP_RECHECK;
                    s_sweep_tick = now;
                    return -1;
                }
                if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG) {  /* 求出判断式，非零才执行分支。 */
                    if (s_sweep_min_cm == 0u || (uint16_t)echo_cm < s_sweep_min_cm) {  /* 任一条件成立时。 */
                        s_sweep_min_cm = (uint16_t)echo_cm;  /* 计算并保存扫掠最小厘米。 */
                        s_sweep_min_deg = s_sweep_angle;  /* 设置扫掠最小角度，取值为扫掠角度。 */
                    }
                }
            } else if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG)  /* 前面分支未命中，求出判断式，非零才执行分支。 */
                s_sweep_side_missing = 1;  /* 将s_sweep_side_missing置为1。 */
            sweep_advance(now);  /* 切换侧扫角度或结束本轮扫描。 */
        } else if (now - s_sweep_tick >= SERVO_SWEEP_MEASURE_MS / CONTROL_PERIOD_MS) {  /* 前面分支未命中，检查经过的节拍是否满足时间限制。 */
            if (s_sweep_angle <= SERVO_SWEEP_LOW_DEG + SERVO_SWEEP_STEP_DEG)  /* 求出判断式，非零才执行分支。 */
                s_sweep_side_missing = 1;  /* 将s_sweep_side_missing置为1。 */
            sweep_advance(now);  /* 切换侧扫角度或结束本轮扫描。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case SERVO_SWEEP_RECHECK:
        /* 复测时车轮静止。一次有效距离超过制动值就继续，
         * 近距、无回波或没有新结果都保持停车，不再要求额外净空。 */
        if (s_sweep_front_blocked) break;
        if (now - s_sweep_tick >= 400u / CONTROL_PERIOD_MS) {
            s_sweep_front_blocked = 1;  /* 持续近障或失去测距时不允许延迟自启动。 */
        } else if (echo_cm > (int16_t)OBSTACLE_BRAKE_CM) {
            /* 从正前重新向右扫。旧的侧距不能决定是否回线。 */
            s_sweep_dir = -1;
            s_sweep_min_cm = s_sweep_min_deg = s_sweep_side_missing = 0;
            s_sweep_cycle_done = 0;
            sweep_advance(now);
        }
        break;
    default:  /* 处理未列出的取值。 */
        s_sweep_state = SERVO_SWEEP_IDLE;  /* 设置扫掠状态，取值为SERVO_SWEEP_IDLE。 */
        break;  /* 退出本层循环或选择结构。 */
    }
    return side;  /* 返回侧向。 */
}

static void scan_begin(uint32_t now)  /* 接口用途：初始化扫描进度。 */
{
    uint16_t span;  /* 声明span。 */
    /* 扫描和雷达共用舵机，开始扫描时终止雷达。 */
    s_radar_state = SERVO_RADAR_IDLE;  /* 设置侧向测距状态，取值为SERVO_RADAR_IDLE。 */
    s_sweep_state = SERVO_SWEEP_IDLE;  /* 设置扫掠状态，取值为SERVO_SWEEP_IDLE。 */
#if SERVO_RADAR_ENABLE  /* 编译时选择对应实现。 */
    s_radar_next = 0;  /* 清零或复位侧向测距下一。 */
#endif  /* 结束条件编译范围。 */
    s_scan_request = 0;  /* 清零或复位s_scan_request。 */
    s_scan_done = 0;  /* 清零或复位扫描完成标志。 */
    s_scan_min_cm = 0;  /* 清零或复位扫描最小厘米。 */
    s_scan_min_deg = SERVO_SCAN_START_DEG;  /* 设置扫描最小角度，取值为SERVO_SCAN_START_DEG。 */
    s_scan_angle = SERVO_SCAN_START_DEG;  /* 设置扫描角度，取值为SERVO_SCAN_START_DEG。 */
    /* 支持 0→180 和 180→0 两种扫法；用步数收尾，避免无符号角度
     * 和 0 比较时编译器报 pointless comparison。 */
    if (SERVO_SCAN_START_DEG <= SERVO_SCAN_END_DEG) {  /* SERVO_SCAN_START_DEG不超过SERVO_SCAN_END_DEG时。 */
        s_scan_dir = 1;  /* 将扫描方向置为1。 */
        span = (uint16_t)(SERVO_SCAN_END_DEG - SERVO_SCAN_START_DEG);  /* 计算并保存span。 */
    } else {  /* 前面分支未命中。 */
        s_scan_dir = -1;  /* 计算并保存扫描方向。 */
        span = (uint16_t)(SERVO_SCAN_START_DEG - SERVO_SCAN_END_DEG);  /* 计算并保存span。 */
    }
    s_scan_steps = (uint8_t)((span + SERVO_SCAN_STEP_DEG - 1u) / SERVO_SCAN_STEP_DEG);  /* 计算并保存s_scan_steps。 */
    servo_pulse(s_scan_angle);  /* 把角度换算成定时器比较值。 */
    s_scan_state = SERVO_SCAN_SETTLE;  /* 设置扫描状态，取值为SERVO_SCAN_SETTLE。 */
    s_scan_tick = now;  /* 设置扫描时刻，取值为当前控制拍。 */
}

static void scan_advance(uint32_t now)  /* 接口用途：推进测距位置并等待稳定。 */
{
    int16_t next;  /* 声明下一索引或候选值。 */
    if (s_scan_steps == 0u) {  /* s_scan_steps等于0u时。 */
        servo_pulse(SERVO_FRONT_DEG);  /* 把角度换算成定时器比较值。 */
        s_scan_state = SERVO_SCAN_RETURN;  /* 设置扫描状态，取值为SERVO_SCAN_RETURN。 */
        s_scan_tick = now;  /* 设置扫描时刻，取值为当前控制拍。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    s_scan_steps--;  /* s_scan_steps减一。 */
    next = (int16_t)s_scan_angle + (int16_t)s_scan_dir * (int16_t)SERVO_SCAN_STEP_DEG;  /* 计算并保存下一索引或候选值。 */
    if (s_scan_dir > 0 && next > (int16_t)SERVO_SCAN_END_DEG) next = (int16_t)SERVO_SCAN_END_DEG;  /* 所列条件同时成立时，计算并保存下一索引或候选值。 */
    if (s_scan_dir < 0 && next < (int16_t)SERVO_SCAN_END_DEG) next = (int16_t)SERVO_SCAN_END_DEG;  /* 所列条件同时成立时，计算并保存下一索引或候选值。 */
    if (next < 0) next = 0;  /* 下一索引或候选值小于0时，清零或复位下一索引或候选值。 */
    if (next > 180) next = 180;  /* 下一索引或候选值超过180时，设置下一索引或候选值，取值为180。 */
    s_scan_angle = (uint8_t)next;  /* 计算并保存扫描角度。 */
    servo_pulse(s_scan_angle);  /* 把角度换算成定时器比较值。 */
    s_scan_state = SERVO_SCAN_SETTLE;  /* 设置扫描状态，取值为SERVO_SCAN_SETTLE。 */
    s_scan_tick = now;  /* 设置扫描时刻，取值为当前控制拍。 */
}

void servo_scan_step(uint32_t now, int16_t echo_cm)  /* 接口用途：推进非阻塞扫描状态机。 */
{
    /* 手动/避障切角后的稳定窗口，期间 servo_at_front() 返回 0。 */
    if (s_move_wait) {  /* s_move_wait非零时。 */
        if (s_move_tick == 0u) s_move_tick = now;  /* s_move_tick等于0u时，设置s_move_tick，取值为当前控制拍。 */
        else if (now - s_move_tick >= SERVO_MOVE_SETTLE_MS / CONTROL_PERIOD_MS)  /* 前面分支未命中，检查经过的节拍是否满足时间限制。 */
            s_move_wait = 0;  /* 清零或复位s_move_wait。 */
    }
    if (s_scan_state == SERVO_SCAN_IDLE) {  /* 扫描状态等于SERVO_SCAN_IDLE时。 */
        if (s_scan_request) scan_begin(now);  /* s_scan_request非零时，初始化扫描进度。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }

    switch (s_scan_state) {  /* 按当前值分派到对应的 case 分支。 */
    case SERVO_SCAN_SETTLE:  /* 处理SERVO_SCAN_SETTLE。 */
        if (now - s_scan_tick >= SERVO_SETTLE_MS / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            s_scan_state = SERVO_SCAN_MEASURE;  /* 设置扫描状态，取值为SERVO_SCAN_MEASURE。 */
            s_scan_tick = now;  /* 设置扫描时刻，取值为当前控制拍。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case SERVO_SCAN_MEASURE:  /* 处理SERVO_SCAN_MEASURE。 */
        if (echo_cm > 0) {  /* 本次测距厘米数超过0时。 */
            if (s_scan_min_cm == 0u || (uint16_t)echo_cm < s_scan_min_cm) {  /* 任一条件成立时。 */
                s_scan_min_cm = (uint16_t)echo_cm;  /* 计算并保存扫描最小厘米。 */
                s_scan_min_deg = s_scan_angle;  /* 设置扫描最小角度，取值为扫描角度。 */
            }
            scan_advance(now);  /* 推进测距位置并等待稳定。 */
        } else if (now - s_scan_tick >= SERVO_MEASURE_MS / CONTROL_PERIOD_MS) {  /* 前面分支未命中，检查经过的节拍是否满足时间限制。 */
            /* 无回波或本拍没有新结果：窗口结束就换下一个角度。 */
            scan_advance(now);  /* 推进测距位置并等待稳定。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    case SERVO_SCAN_RETURN:  /* 处理SERVO_SCAN_RETURN。 */
        /* 回程可能是一次 180° 大角度移动，给两倍稳定时间再交还控制。 */
        if (now - s_scan_tick >= (2u * SERVO_SETTLE_MS) / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
            s_scan_state = SERVO_SCAN_IDLE;  /* 设置扫描状态，取值为SERVO_SCAN_IDLE。 */
            s_scan_done = 1;  /* 将扫描完成标志置为1。 */
        }
        break;  /* 退出本层循环或选择结构。 */
    default:  /* 处理未列出的取值。 */
        s_scan_state = SERVO_SCAN_IDLE;  /* 设置扫描状态，取值为SERVO_SCAN_IDLE。 */
        break;  /* 退出本层循环或选择结构。 */
    }
}

#else /* SERVO_ENABLE == 0 */

void servo_init(void) { }  /* 接口用途：配置舵机PWM并执行上电动作。 */
void servo_set_angle(uint8_t deg) { (void)deg; }  /* 接口用途：设置舵机目标角。 */
uint8_t servo_get_angle(void) { return 0; }  /* 接口用途：控制舵机 servo_get_angle。 */
void servo_scan_request(void) { }  /* 接口用途：控制舵机 servo_scan_request。 */
uint8_t servo_scan_active(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_active。 */
void servo_scan_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; }  /* 接口用途：推进非阻塞扫描状态机。 */
uint8_t servo_scan_take_done(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_take_done。 */
uint16_t servo_scan_min_cm(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_min_cm。 */
uint8_t servo_scan_min_deg(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_min_deg。 */
void servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow)  /* 接口用途：控制舵机 servo_radar_step。 */
{ (void)now; (void)echo_cm; (void)allow; }
uint8_t servo_radar_active(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_active。 */
void servo_sweep_begin(uint32_t now) { (void)now; }  /* 接口用途：启动右侧扫描。 */
void servo_sweep_stop(uint32_t now) { (void)now; }  /* 接口用途：停止侧扫并让探头回正。 */
int16_t servo_sweep_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; return -1; }  /* 接口用途：处理当前回波并推进侧扫。 */
uint8_t servo_sweep_active(void) { return 0; }  /* 接口用途：控制舵机 servo_sweep_active。 */
uint8_t servo_sweep_checking(void) { return 0; }
uint8_t servo_sweep_front_blocked(void) { return 0; }  /* 接口用途：控制舵机 servo_sweep_front_blocked。 */
uint8_t servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg)  /* 接口用途：控制舵机 servo_sweep_take_cycle。 */
{ (void)min_cm; (void)min_deg; return 0; }
uint8_t servo_at_front(void) { return 1; }  /* 接口用途：控制舵机 servo_at_front。 */
uint8_t servo_side_ready(void) { return 0; }  /* 接口用途：控制舵机 servo_side_ready。 */
uint8_t servo_radar_take_done(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_take_done。 */
uint16_t servo_radar_min_cm(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_min_cm。 */
uint8_t servo_radar_min_deg(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_min_deg。 */

#endif  /* 结束条件编译范围。 */
