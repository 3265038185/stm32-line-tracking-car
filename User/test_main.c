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

#include "main.h"  /* 引入main.h中的接口与类型。 */
#include "logging.h"  /* 引入logging.h中的接口与类型。 */

/*
 * 测试入口不使用正式 main.c，因此不会自动提供 g_car。
 * bluetooth.c 的在线命令解析仍需要访问 PID 对象，
 * 所以测试入口提供一个独立的全局控制状态实例，避免链接错误。
 * 这与正式循迹程序的 g_car 不是同一个实例，互不冲突。
 */
car_state_t g_car;  /* 声明整车状态。 */

/*
 * 【测试程序说明】本文件是备用的电机系统辨识程序，不是当前正式 main；
 * 它执行静止基线、PWM 阶跃和停止三个阶段，并通过蓝牙导出采样数据；
 * 使用它时需要在 Keil 工程中把正式 main.c 替换为本文件。
 */

/* main.c 被从 Keil 工程移除后，这些基础初始化函数也必须由测试入口提供。 */
void afio_remap_config(void)  /* 接口用途：配置复用引脚映射。 */
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); /* 释放 PB4 */
    GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);  /* 设置外设引脚复用方式。 */
}

void gpio_led_init(void)  /* 接口用途：配置指示灯输出。 */
{
    GPIO_InitTypeDef g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Mode  = GPIO_Mode_Out_PP;  /* 设置引脚输入输出模式，取值为GPIO_Mode_Out_PP。 */
    g.GPIO_Speed = GPIO_Speed_50MHz;  /* 设置输出驱动速率，取值为GPIO_Speed_50MHz。 */
    g.GPIO_Pin   = GPIO_Pin_13;  /* 设置待配置引脚，取值为GPIO_Pin_13。 */
    GPIO_Init(GPIOC, &g);  /* 应用引脚配置。 */
    GPIO_SetBits(GPIOC, GPIO_Pin_13); /* 板载 LED 默认熄灭 */
}

void signal_led_on(void)  /* 接口用途：点亮低电平有效的指示灯。 */
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_13); /* 板载 LED 低电平点亮 */
}

static volatile uint32_t g_test_ms;  /* 跨调用保留g_test_ms。 */
static uint32_t g_log_start_ms;  /* 跨调用保留g_log_start_ms。 */

/* 测试程序独立使用 1 ms SysTick，不能用空循环估算时间。 */
void SysTick_Handler(void)  /* 接口用途：每毫秒采集交叉信号，累计十次通知主循环。 */
{
    g_test_ms++;  /* g_test_ms加一。 */
}

static void delay_ms(uint32_t ms)  /* 接口用途：按毫秒等待。 */
{
    uint32_t start = g_test_ms;  /* 设置起点，取值为g_test_ms。 */
    while ((uint32_t)(g_test_ms - start) < ms) {  /* 条件为真就重复，条件失效后退出循环。 */
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
    }
}

/* 此测试入口用于电机阶跃实验。
 * cmd 是本次采样对应的前轮 PWM 指令；
 * 记录的反馈单位是最近 20 ms 内的编码器计数，供之后在电脑上分析。 */
static void sample_once(int16_t cmd)  /* 接口用途：记录一个试验采样点。 */
{
    uint32_t start = g_test_ms;  /* 设置起点，取值为g_test_ms。 */

    /* 发送读数命令后等待回帧；等待期间仍轮询接收缓冲区。 */
    at8236_read_encoder_20ms();  /* 操作电机驱动板 at8236_read_encoder_20ms。 */
    while ((uint32_t)(g_test_ms - start) < 5u) {  /* 条件为真就重复，条件失效后退出循环。 */
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
    }
    at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
    log_add_at(g_test_ms - g_log_start_ms, cmd,
               (int16_t)at8236_encoder_20ms(AT8236_CH_FL),
               (int16_t)at8236_encoder_20ms(AT8236_CH_FR), 0);  /* 处理试验记录 log_add_at。 */

    /* 从本次采样开始到下一次采样严格保持 20 ms。 */
    while ((uint32_t)(g_test_ms - start) < LOG_SAMPLE_PERIOD_MS) {  /* 条件为真就重复，条件失效后退出循环。 */
        at8236_poll();  /* 解析已收齐的驱动板数据帧。 */
    }
}

int main(void)  /* 接口用途：运行固件主循环。 */
{
    uint16_t i;  /* 声明i。 */

    afio_remap_config();  /* 配置复用引脚映射。 */
    gpio_led_init();  /* 配置指示灯输出。 */
    at8236_init();  /* 初始化电机串口、DMA和反馈中断。 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
    bluetooth_init();  /* 配置USB转串口的USART3。 */
    pid_init(&g_car.pid);  /* 装入Q8增益并复位控制器。 */
#endif  /* 结束条件编译范围。 */
    if (SysTick_Config(SYSCLK_HZ / 1000u)) {  /* 求出判断式，非零才执行分支。 */
        while (1);  /* 条件为真就重复，条件失效后退出循环。 */
    }
    log_reset();  /* 处理试验记录 log_reset。 */
    delay_ms(500);  /* 按毫秒等待。 */
    g_log_start_ms = g_test_ms;  /* 设置g_log_start_ms，取值为g_test_ms。 */

    /* 基线：前左和前右同时为 0，50 点。 */
    at8236_set_pwm_front(0, 0);  /* 操作电机驱动板 at8236_set_pwm_front。 */
    for (i = 0; i < 50; i++) sample_once(0);  /* 按初值、继续条件和步进依次处理各项。 */

    /* 阶跃：前左和前右同时为 600，150 点。 */
    for (i = 0; i < 150; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        at8236_set_pwm_front(600, 600);  /* 操作电机驱动板 at8236_set_pwm_front。 */
        sample_once(600);  /* 记录一个试验采样点。 */
    }

    /* 回落：停止，50 点，便于观察停机响应。 */
    at8236_set_pwm_front(0, 0);  /* 操作电机驱动板 at8236_set_pwm_front。 */
    for (i = 0; i < 50; i++) sample_once(0);  /* 按初值、继续条件和步进依次处理各项。 */

    at8236_set_pwm_front(0, 0);  /* 操作电机驱动板 at8236_set_pwm_front。 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
    /* 启用 USART3 后可通过 USB 转 TTL 导出 CSV。 */
    log_dump_csv();  /* 处理试验记录 log_dump_csv。 */
#endif  /* 结束条件编译范围。 */
    signal_led_on();  /* 点亮低电平有效的指示灯。 */

    while (1) at8236_poll();  /* 条件为真就重复，条件失效后退出循环。 */
}
