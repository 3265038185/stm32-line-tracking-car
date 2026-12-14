/**
 ******************************************************************************
 * @file    test_main.c
 * @brief   AT8236 前轮开环阶跃辨识测试程序。
 *
 * 时序：1 s PWM=0 -> 3 s PWM=600 -> 1 s PWM=0，每 20 ms 记录一次。
 * 输出：通过 HC-05 导出 t_ms,cmd,speed_fl,speed_fr,error CSV。
 *
 * 使用：在 Keil 中从工程移除 main.c，再加入本文件；烧录后保存蓝牙输出
 * 为 matlab/motor_step.csv，最后运行 matlab/sysid_motor.m。
 * 该程序默认只辨识前左、前右；四个通道均为编码器电机，需要时可改为逐轮测试。
 ******************************************************************************
 */
/* 本文件有独立的 main，用来测量电机响应。正式循迹使用 main.c；同一个固件只能有一个 main 入口。采集的输入和反馈可用于离线分析。 */

#include "main.h"
#include "logging.h"

/*
 * 测试入口不使用正式 main.c，因此不会自动提供 g_car。
 * bluetooth.c 的在线命令解析仍需要访问 PID 对象，
 * 所以测试入口提供一个独立的全局控制状态实例，避免链接错误。
 * 这与正式循迹程序的 g_car 不是同一个实例，互不冲突。
 */
car_state_t g_car;

/*
 * 【测试程序说明】本文件是备用的电机系统辨识程序，不是当前正式 main；
 * 它执行静止基线、PWM 阶跃和停止三个阶段，并通过蓝牙导出采样数据；
 * 使用它时需要在 Keil 工程中把正式 main.c 替换为本文件。
 */

/* main.c 被从 Keil 工程移除后，这些基础初始化函数也必须由测试入口提供。 */
void afio_remap_config(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); /* 释放 PB4 */
    GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);
}

void gpio_led_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_StructInit(&g);
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Pin   = GPIO_Pin_13;
    GPIO_Init(GPIOC, &g);
    GPIO_SetBits(GPIOC, GPIO_Pin_13); /* 板载 LED 默认熄灭 */
}

void signal_led_on(void)
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_13); /* 板载 LED 低电平点亮 */
}

static volatile uint32_t g_test_ms;
static uint32_t g_log_start_ms;

/* 测试程序独立使用 1 ms SysTick，不能用空循环估算时间。 */
void SysTick_Handler(void)
{
    g_test_ms++;
}

static void delay_ms(uint32_t ms)
{
    uint32_t start = g_test_ms;
    while ((uint32_t)(g_test_ms - start) < ms) {
        at8236_poll();
    }
}

/* 此测试入口用于电机阶跃实验。
 * cmd 是本次采样对应的前轮 PWM 指令；
 * 记录的反馈单位是最近 20 ms 内的编码器计数，供之后在电脑上分析。 */
static void sample_once(int16_t cmd)
{
    uint32_t start = g_test_ms;

    /* 发送读数命令后等待回帧；等待期间仍轮询接收缓冲区。 */
    at8236_read_encoder_20ms();
    while ((uint32_t)(g_test_ms - start) < 5u) {
        at8236_poll();
    }
    at8236_poll();
    log_add_at(g_test_ms - g_log_start_ms, cmd,
               (int16_t)at8236_encoder_20ms(AT8236_CH_FL),
               (int16_t)at8236_encoder_20ms(AT8236_CH_FR), 0);

    /* 从本次采样开始到下一次采样严格保持 20 ms。 */
    while ((uint32_t)(g_test_ms - start) < LOG_SAMPLE_PERIOD_MS) {
        at8236_poll();
    }
}

int main(void)
{
    uint16_t i;

    afio_remap_config();
    gpio_led_init();
    at8236_init();
#if USE_BLUETOOTH
    bluetooth_init();
    pid_init(&g_car.pid);
#endif
    if (SysTick_Config(SYSCLK_HZ / 1000u)) {
        while (1);
    }
    log_reset();
    delay_ms(500);
    g_log_start_ms = g_test_ms;

    /* 基线：前左和前右同时为 0，50 点。 */
    at8236_set_pwm_front(0, 0);
    for (i = 0; i < 50; i++) sample_once(0);

    /* 阶跃：前左和前右同时为 600，150 点。 */
    for (i = 0; i < 150; i++) {
        at8236_set_pwm_front(600, 600);
        sample_once(600);
    }

    /* 回落：停止，50 点，便于观察停机响应。 */
    at8236_set_pwm_front(0, 0);
    for (i = 0; i < 50; i++) sample_once(0);

    at8236_set_pwm_front(0, 0);
#if USE_BLUETOOTH
    /* 启用 USART3 后可通过 USB 转 TTL 导出 CSV。 */
    log_dump_csv();
#endif
    signal_led_on();

    while (1) at8236_poll();
}
