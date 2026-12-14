/**
 ******************************************************************************
 * @file    at8236.c
 * @brief   松甲四路 AT8236 编码器电机驱动板（四轮）串口驱动。
 *
 * 协议（115200 8N1，文本，$ 开头 ! 结尾）：
 *   $MOTOR_4CH_SET:1!                     设置电机类型 1=TT 马达
 *   $MOTOR_PARAM:轮径cm,编码器环线数,减速比!  设置里程换算参数
 *   $Car:a,b,c,d!                         闭环设定 4 轮速度，范围 -1~1
 *   $MOTOR_4CH_READ:encoder_total!        读累计编码器（返回 $MOTOR_4CH_Encoder_Total:a,b,c,d!）
 *
 * 
 ******************************************************************************
 */
/* 初学者导读
 * 把板端通道编号、车身左右和串口报文顺序分开核对。USART1 TX 发送轮令，RX 接收编码器帧。驱动板收到命令与轮胎实际转动是两个事件，因此主控会分别记录命令及回传进度。
 */
#include <string.h>  /* 引入string.h中的接口与类型。 */
#include "at8236.h"  /* 引入at8236.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

/*
 * 【串口通信基础】USART1 按 115200、8N1 发送字符；
 * $ 表示命令开始，! 表示命令结束；
 * USART1_IRQHandler() 逐字节收集，at8236_poll() 解析完整帧，
 * 这样可以避免在中断函数里执行复杂的字符串处理。
 */

static volatile int32_t s_encoder_total[4] = {0, 0, 0, 0};  /* 4 通道累计编码器 */
static volatile int32_t s_encoder_20ms[4]  = {0, 0, 0, 0};  /* 4 通道 20ms 计数（速度） */
/* 中断填下一格，主循环解析所有已提交整帧。驱动板可能对每条电机命令回 ACK，
 * 3 帧队列在多帧/OLED 阻塞时会被覆盖，导致编码器 Total 帧丢失报 NO ENC。 */
static char rx_frames[8][80];  /* 跨调用保留rx_frames[8][80]。 */
static volatile uint8_t rx_read, rx_write;  /* 跨调用保留接收队列读位置、接收队列写位置。 */
static uint8_t rx_length;  /* 跨调用保留当前帧长度。 */
static volatile uint32_t received_bytes, receive_errors;  /* 跨调用保留received_bytes、receive_errors。 */
static uint32_t encoder_requests;  /* 跨调用保留编码器查询次数。 */
static char last_reply[sizeof(rx_frames[0])];  /* 跨调用保留last_reply[sizeof(rx_frames[0])]。 */

uint32_t at8236_rx_bytes(void) { return received_bytes; }  /* 接口用途：操作电机驱动板 at8236_rx_bytes。 */
uint32_t at8236_rx_errors(void) { return receive_errors; }  /* 接口用途：操作电机驱动板 at8236_rx_errors。 */
uint32_t at8236_requests(void) { return encoder_requests; }  /* 接口用途：操作电机驱动板 at8236_requests。 */
const char *at8236_last_reply(void) { return last_reply; }  /* 接口用途：操作电机驱动板 at8236_last_reply。 */

/*
 * AT8236 在接收设置命令后需要一点处理时间。
 * 这里在初始化阶段使用忙等待，不依赖 SysTick，因为 at8236_init()
 * 发生在系统节拍初始化之前。
 */
static void at8236_delay_ms(uint32_t ms)  /* 接口用途：操作电机驱动板 at8236_delay_ms。 */
{
    volatile uint32_t i;  /* 声明i。 */
    while (ms--) {  /* 条件为真就重复，条件失效后退出循环。 */
        for (i = 0; i < 9000u; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
            __NOP();  /* 执行一个空操作。 */
        }
    }
}

/* USART1 接收在中断里写入缓冲区，主循环 at8236_poll() 负责解析，
 * 两边共享的状态必须使用 volatile，避免编译器优化掉检查。 */

/* ---------- USART1 发送 ---------- */
/* 轮速指令和查询共用一个 DMA 缓冲。主循环仅在空闲时追加查询。 */
uint8_t at8236_tx_ready(void)  /* 接口用途：操作电机驱动板 at8236_tx_ready。 */
{
#ifndef CAR_HOST_REPLAY  /* 未定义此宏时才编译下文。 */
    return !DMA1_Channel4->CNDTR || (DMA1->ISR & DMA_ISR_TEIF4);  /* 发送计数归零或发生传输错误时返回真。 */
#else  /* 编译另一种配置。 */
    return 1;  /* 返回1。 */
#endif  /* 结束条件编译范围。 */
}

static void at8236_send_str(const char *s)  /* 接口用途：发送驱动板协议字符串。 */
{
#ifndef CAR_HOST_REPLAY  /* 未定义此宏时才编译下文。 */
    /* USART1_TX uses DMA1 channel 4. Keep the frame alive after the caller returns.
     * Back-to-back commands wait for the previous transfer only, preserving order. */
    static unsigned char tx_frame[80];  /* 跨调用保留tx_frame[80]。 */
    size_t length = strlen(s);  /* 计算结束符之前的字节个数，写入length。 */
    while (length) {  /* 条件为真就重复，条件失效后退出循环。 */
        size_t chunk = length > sizeof(tx_frame) ? sizeof(tx_frame) : length;  /* 按条件选择两个候选值之一，写入chunk。 */
        while (!at8236_tx_ready()) {}  /* 条件为真就重复，条件失效后退出循环。 */
        DMA1_Channel4->CCR = 0;  /* 清零或复位DMA1_Channel4->CCR。 */
        DMA1->IFCR = DMA_IFCR_CGIF4;  /* 设置DMA1->IFCR，取值为DMA_IFCR_CGIF4。 */
        memcpy(tx_frame,s,chunk);  /* 按字节复制数据。 */
        DMA1_Channel4->CMAR = (uint32_t)tx_frame;  /* 计算并保存DMA1_Channel4->CMAR。 */
        DMA1_Channel4->CPAR = (uint32_t)&AT8236_USART->DR;  /* 计算并保存DMA1_Channel4->CPAR。 */
        DMA1_Channel4->CNDTR = chunk;  /* 设置DMA1_Channel4->CNDTR，取值为chunk。 */
        DMA1_Channel4->CCR = DMA_CCR1_MINC | DMA_CCR1_DIR | DMA_CCR1_EN;  /* 计算并保存DMA1_Channel4->CCR。 */
        length -= chunk;  /* length扣除右侧量。 */
        s += chunk;  /* s累加右侧增量。 */
    }
#else  /* 编译另一种配置。 */
    while (*s) {  /* 条件为真就重复，条件失效后退出循环。 */
        while (USART_GetFlagStatus(AT8236_USART, USART_FLAG_TXE) == RESET);  /* 条件为真就重复，条件失效后退出循环。 */
        USART_SendData(AT8236_USART, (uint16_t)(*s++));  /* 将待发字节写入串口数据寄存器。 */
    }
#endif  /* 结束条件编译范围。 */
}

/* 速度 -1000~1000 → "-1.000"~"1.000"，保留千分位以支持平滑升降速。 */
static char *fmt_speed(char *dst, int16_t v)  /* 接口用途：将带符号的轮速拼为协议要求的小数。 */
{
    int32_t n = v;  /* 设置n，取值为v。 */
    if (n < 0) { *dst++ = '-'; n = -n; }  /* n小于0时，dst加一，计算并保存n。 */
    if (n > 1000) n = 1000;  /* n超过1000时，设置n，取值为1000。 */
    *dst++ = (char)('0' + n / 1000);            /* 整数位 0/1 */
    *dst++ = '.';  /* dst加一。 */
    *dst++ = (char)('0' + (n % 1000) / 100);    /* 十分位 */
    *dst++ = (char)('0' + (n % 100) / 10);      /* 百分位 */
    *dst++ = (char)('0' + n % 10);             /* 千分位，避免小目标截断成0 */
    *dst = '\0';  /* 计算并保存dst。 */
    return dst;  /* 返回dst。 */
}

/* 无符号整数转字符串，返回结尾指针 */
#if AT8236_WRITE_CONFIG_ON_BOOT  /* 编译时选择对应实现。 */
static char *fmt_uint(char *dst, uint32_t n)  /* 接口用途：将非负整数逐位写入发送缓冲。 */
{
    char tmp[12];  /* 声明tmp[12]。 */
    uint8_t i = 0;  /* 清零或复位i。 */
    if (n == 0) tmp[i++] = '0';  /* n等于0时，tmp[i加一。 */
    while (n) { tmp[i++] = (char)('0' + (n % 10)); n /= 10; }  /* 条件为真就重复，条件失效后退出循环。 */
    while (i > 0) *dst++ = tmp[--i];  /* 条件为真就重复，条件失效后退出循环。 */
    return dst;  /* 返回dst。 */
}
#endif  /* 结束条件编译范围。 */

/* ---------- 初始化 ---------- */
void at8236_init(void)  /* 接口用途：初始化电机串口、DMA和反馈中断。 */
{
    GPIO_InitTypeDef  g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    USART_InitTypeDef u;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    NVIC_InitTypeDef  nv;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    uint16_t boot_repeat;  /* 声明boot_repeat。 */

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO | RCC_APB2Periph_USART1, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */

    /*
     * PA9 = USART1_TX：接 AT8236 的 RX；
     * PA10 = USART1_RX：接 AT8236 的 TX；
     * 两块板必须共地，串口电平必须是 3.3 V 兼容电平。
     */
    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Pin   = AT8236_TX_PIN;  /* 设置待配置引脚，取值为AT8236_TX_PIN。 */
    g.GPIO_Mode  = GPIO_Mode_AF_PP;  /* 设置引脚输入输出模式，取值为GPIO_Mode_AF_PP。 */
    g.GPIO_Speed = GPIO_Speed_50MHz;  /* 设置输出驱动速率，取值为GPIO_Speed_50MHz。 */
    GPIO_Init(AT8236_PORT, &g);  /* 应用引脚配置。 */

    g.GPIO_Pin  = AT8236_RX_PIN;  /* 设置待配置引脚，取值为AT8236_RX_PIN。 */
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;  /* 设置引脚输入输出模式，取值为GPIO_Mode_IN_FLOATING。 */
    GPIO_Init(AT8236_PORT, &g);  /* 应用引脚配置。 */

    USART_StructInit(&u);  /* 配置串口 USART_StructInit。 */
    u.USART_BaudRate            = AT8236_BAUD;  /* 设置串口波特率，取值为AT8236_BAUD。 */
    u.USART_WordLength          = USART_WordLength_8b;  /* 设置u.USART_WordLength，取值为USART_WordLength_8b。 */
    u.USART_StopBits            = USART_StopBits_1;  /* 设置u.USART_StopBits，取值为USART_StopBits_1。 */
    u.USART_Parity              = USART_Parity_No;  /* 设置u.USART_Parity，取值为USART_Parity_No。 */
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;  /* 设置u.USART_HardwareFlowControl，取值为USART_HardwareFlowControl_None。 */
    u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;  /* 计算并保存u.USART_Mode。 */
    USART_Init(AT8236_USART, &u);  /* 应用波特率和串口帧格式。 */
    USART_Cmd(AT8236_USART, ENABLE);  /* 配置串口 USART_Cmd。 */
#ifndef CAR_HOST_REPLAY  /* 未定义此宏时才编译下文。 */
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    USART_DMACmd(AT8236_USART, USART_DMAReq_Tx, ENABLE);  /* 配置串口 USART_DMACmd。 */
#endif  /* 结束条件编译范围。 */

    /*
     * 立刻清除驱动板可能保留的上一条速度命令。
     * 这条命令必须放在初始化延时和电机参数配置之前，
     * 避免单片机重新上电时电机先按旧目标速度转动。
     */
    /* 驱动板冷启动时可能尚未接收串口，不能只发一次停车。
     * 此等待为启动容忍时间，并非已经收到板端就绪确认。
     * 不更改板端参数，也不假设参数断电后一定保存。 */
    for (boot_repeat = 0; boot_repeat < AT8236_BOOT_STOP_REPEATS; boot_repeat++) {  /* 按初值、继续条件和步进依次处理各项。 */
        at8236_send_str("$Car:0.00,0.00,0.00,0.00!");  /* 发送驱动板协议字符串。 */
        at8236_delay_ms(100u);  /* 操作电机驱动板 at8236_delay_ms。 */
    }

    /* 接收中断 */
    /* CR1.RXNEIE 允许收到字节时发出中断请求；NVIC 也须使能对应 IRQ。观察接收请看软件统计，读取 DR 会取走字节。 */
    USART_ITConfig(AT8236_USART, USART_IT_RXNE, ENABLE);  /* 配置串口中断源。 */
    nv.NVIC_IRQChannel = USART1_IRQn;  /* 设置中断通道，取值为USART1_IRQn。 */
    nv.NVIC_IRQChannelPreemptionPriority = 1;  /* 将抢占优先级置为1。 */
    nv.NVIC_IRQChannelSubPriority = 1;  /* 将同级响应顺序置为1。 */
    nv.NVIC_IRQChannelCmd = ENABLE;  /* 设置中断使能开关，取值为ENABLE。 */
    NVIC_Init(&nv);  /* 应用中断通道与优先级。 */

    /* 发送初始化命令：电机类型 + 里程参数（轮径cm,环线数,减速比） */
#if AT8236_WRITE_CONFIG_ON_BOOT  /* 编译时选择对应实现。 */
    {
        char cmd[40];  /* 声明cmd[40]。 */
        char *p = cmd;  /* 设置p，取值为cmd。 */
        *p++ = '$'; *p++ = 'M'; *p++ = 'O'; *p++ = 'T'; *p++ = 'O'; *p++ = 'R';  /* p加一，p加一，p加一，p加一，p加一，p加一。 */
        *p++ = '_'; *p++ = '4'; *p++ = 'C'; *p++ = 'H'; *p++ = '_'; *p++ = 'S';  /* p加一，p加一，p加一，p加一，p加一，p加一。 */
        *p++ = 'E'; *p++ = 'T'; *p++ = ':';  /* p加一，p加一，p加一。 */
        p = fmt_uint(p, AT8236_MOTOR_TYPE);  /* 将非负整数逐位写入发送缓冲，写入p。 */
        *p++ = '!'; *p = '\0';  /* p加一，计算并保存p。 */
        at8236_send_str(cmd);  /* 发送驱动板协议字符串。 */
        at8236_delay_ms(50u);  /* 操作电机驱动板 at8236_delay_ms。 */

        /*
         * 只有确认本车编码器反馈方向后才允许写入，不能照搬例程极性。
         * 资料例程发送的命令名称为 ENCPDER_POLARITY（板端协议拼写如此）。
         */
        p = cmd;  /* 设置p，取值为cmd。 */
        *p++ = '$'; *p++ = 'M'; *p++ = 'O'; *p++ = 'T'; *p++ = 'O'; *p++ = 'R';  /* p加一，p加一，p加一，p加一，p加一，p加一。 */
        *p++ = '_'; *p++ = '4'; *p++ = 'C'; *p++ = 'H'; *p++ = '_'; *p++ = 'S';  /* p加一，p加一，p加一，p加一，p加一，p加一。 */
        *p++ = 'E'; *p++ = 'T'; *p++ = '_'; *p++ = 'E'; *p++ = 'N'; *p++ = 'C';  /* p加一，p加一，p加一，p加一，p加一，p加一。 */
        *p++ = 'P'; *p++ = 'D'; *p++ = 'E'; *p++ = 'R'; *p++ = '_';  /* p加一，p加一，p加一，p加一，p加一。 */
        *p++ = 'P'; *p++ = 'O'; *p++ = 'L'; *p++ = 'A'; *p++ = 'R';  /* p加一，p加一，p加一，p加一，p加一。 */
        *p++ = 'I'; *p++ = 'T'; *p++ = 'Y'; *p++ = ':';  /* p加一，p加一，p加一，p加一。 */
        p = fmt_uint(p, AT8236_ENCODER_POLARITY);  /* 将非负整数逐位写入发送缓冲，写入p。 */
        *p++ = '!'; *p = '\0';  /* p加一，计算并保存p。 */
        at8236_send_str(cmd);  /* 发送驱动板协议字符串。 */
        at8236_delay_ms(50u);  /* 操作电机驱动板 at8236_delay_ms。 */

        p = cmd;  /* 设置p，取值为cmd。 */
        *p++ = '$'; *p++ = 'M'; *p++ = 'O'; *p++ = 'T'; *p++ = 'O'; *p++ = 'R';  /* p加一，p加一，p加一，p加一，p加一，p加一。 */
        *p++ = '_'; *p++ = 'P'; *p++ = 'A'; *p++ = 'R'; *p++ = 'A'; *p++ = 'M'; *p++ = ':';  /* p加一，p加一，p加一，p加一，p加一，p加一，p加一。 */
        p = fmt_uint(p, AT8236_WHEEL_DIAM_CM);   *p++ = ',';  /* 将非负整数逐位写入发送缓冲，写入p，p加一。 */
        p = fmt_uint(p, AT8236_ENCODER_LINES);   *p++ = ',';  /* 将非负整数逐位写入发送缓冲，写入p，p加一。 */
        p = fmt_uint(p, AT8236_GEAR_RATIO);  /* 将非负整数逐位写入发送缓冲，写入p。 */
        *p++ = '!'; *p = '\0';  /* p加一，计算并保存p。 */
        at8236_send_str(cmd);  /* 发送驱动板协议字符串。 */
        at8236_delay_ms(50u);  /* 操作电机驱动板 at8236_delay_ms。 */
    }

#endif  /* 结束条件编译范围。 */
    /* 启动等待结束后再次停车；默认不发送任何参数设置命令。 */
    at8236_send_str("$Car:0.00,0.00,0.00,0.00!");  /* 发送驱动板协议字符串。 */
}

/* ---------- 发送四通道命令 ----------
 * cmd_name 可以是 "$Car" 或 "$Car_Pwm"；
 * ch[0]~ch[3] 依次对应 AT8236 的 A、B、C、D 通道。 */
static void at8236_send_4ch(const char *cmd_name, const int16_t *ch)  /* 接口用途：操作电机驱动板 at8236_send_4ch。 */
{
    char cmd[48];  /* 声明cmd[48]。 */
    char *p = cmd;  /* 设置p，取值为cmd。 */
    int i;  /* 用整数记录当前处理到的下标。 */

    while (*cmd_name) *p++ = *cmd_name++;  /* 条件为真就重复，条件失效后退出循环。 */
    *p++ = ':';  /* p加一。 */
    for (i = 0; i < 4; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        p = fmt_speed(p, ch[i]);  /* 将带符号的轮速拼为协议要求的小数，写入p。 */
        if (i < 3) *p++ = ',';  /* i小于3时，p加一。 */
    }
    *p++ = '!'; *p = '\0';  /* p加一，计算并保存p。 */
    at8236_send_str(cmd);  /* 发送驱动板协议字符串。 */
}

/* ---------- 设置四轮闭环速度 ----------
 * left/right 是经过差速增益及平滑后的左右目标速度。
 * A=后右、B=后左、C=前右、D=前左，方向符号在 car_config.h 中校正。 */
void at8236_set_speed_all(int16_t left, int16_t right)  /* 接口用途：向四轮下发同侧相同的闭环目标。 */
{
    at8236_set_axles(left, right, left, right);  /* 按实际通道和安装方向排列四轮命令。 */
}

/* 所有通道使用同一最终限幅，包括测试入口给出的独立轴目标。 */
static int16_t limit_wheel_speed(int16_t speed)  /* 接口用途：限制单轮指令，防止超过驱动范围。 */
{
    if (speed > DRIVER_COMMAND_LIMIT) return DRIVER_COMMAND_LIMIT;  /* 前进速度目标超过DRIVER_COMMAND_LIMIT时，返回DRIVER_COMMAND_LIMIT。 */
    if (speed < -DRIVER_COMMAND_LIMIT) return -DRIVER_COMMAND_LIMIT;  /* 求出判断式，非零才执行分支，返回反向轮速下限。 */
    return speed;  /* 返回前进速度目标。 */
}

void at8236_set_axles(int16_t left, int16_t right, int16_t rear_left, int16_t rear_right)  /* 接口用途：按实际通道和安装方向排列四轮命令。 */
{
    int16_t ch[4] = {0, 0, 0, 0};  /* 计算并保存ch[4]。 */

    /*
     * 最终输出保护：无论上层传入什么数值，发给 AT8236 的每侧目标
     * 速度都不能超过循迹安全上限。该限幅位于串口命令组装之前，
     * 因此可以防止重启瞬间、PID 瞬态或调用者计算错误导致高速。
     */

    /* 主控制器已对两轴统一放大差速并平滑；这里仅映射实际通道。 */
    ch[AT8236_CH_FL] = limit_wheel_speed(left) * AT8236_FL_SIGN;  /* 限制单轮指令，防止超过驱动范围，写入ch[AT8236_CH_FL]。 */
    ch[AT8236_CH_FR] = limit_wheel_speed(right) * AT8236_FR_SIGN;  /* 限制单轮指令，防止超过驱动范围，写入ch[AT8236_CH_FR]。 */
    ch[AT8236_CH_RL] = limit_wheel_speed(rear_left) * AT8236_RL_SIGN;  /* 限制单轮指令，防止超过驱动范围，写入ch[AT8236_CH_RL]。 */
    ch[AT8236_CH_RR] = limit_wheel_speed(rear_right) * AT8236_RR_SIGN;  /* 限制单轮指令，防止超过驱动范围，写入ch[AT8236_CH_RR]。 */
    at8236_send_4ch("$Car", ch);  /* 操作电机驱动板 at8236_send_4ch。 */
}

/* 测试用：只给前轮两个编码器电机施加开环 PWM，后轮保持 0。 */
void at8236_set_pwm_front(int16_t left, int16_t right)  /* 接口用途：操作电机驱动板 at8236_set_pwm_front。 */
{
    int16_t arr[4] = {0, 0, 0, 0};  /* 计算并保存arr[4]。 */
    arr[AT8236_CH_FL] = left;  /* 设置arr[AT8236_CH_FL]，取值为左侧轮速目标。 */
    arr[AT8236_CH_FR] = right;  /* 设置arr[AT8236_CH_FR]，取值为右侧轮速目标。 */
    at8236_send_4ch("$Car_Pwm", arr);  /* 操作电机驱动板 at8236_send_4ch。 */
}

/* ---------- 读累计编码器 ---------- */
void at8236_read_encoder(void)  /* 接口用途：向驱动板请求四轮累计计数。 */
{
    encoder_requests++;  /* 编码器查询次数加一。 */
    /* 主循环每 100 ms 调用一次，随后由 USART1 接收中断收帧。 */
    at8236_send_str("$MOTOR_4CH_READ:encoder_total!");  /* 发送驱动板协议字符串。 */
}

/* ---------- 读 20ms 计数（=速度） ---------- */
void at8236_read_encoder_20ms(void)  /* 接口用途：操作电机驱动板 at8236_read_encoder_20ms。 */
{
    at8236_send_str("$MOTOR_4CH_READ:encoder_20ms!");  /* 发送驱动板协议字符串。 */
}

int32_t at8236_encoder_total(int ch)  /* 接口用途：读取最近一帧累计轮脉冲。 */
{
    if (ch < 0 || ch > 3) return 0;  /* 任一条件成立时，返回0。 */
    return s_encoder_total[ch];  /* 取指定通道的累计脉冲。 */
}

int32_t at8236_encoder_20ms(int ch)  /* 接口用途：操作电机驱动板 at8236_encoder_20ms。 */
{
    if (ch < 0 || ch > 3) return 0;  /* 任一条件成立时，返回0。 */
    return s_encoder_20ms[ch];  /* 取该通道的20毫秒反馈值。 */
}

/* ---------- 解析返回帧 "....:a,b,c,d!" ---------- */
static uint32_t total_frame;  /* 跨调用保留有效累计帧计数。 */

uint32_t at8236_encoder_frame(void) { return total_frame; }  /* 接口用途：读取有效反馈帧序号。 */

/* s 指向一整条回复，dst 用于接收 A、B、C、D 四个数值。
 * 先在临时数组解析，直到第四个数和结束符也正确才一起写入，避免轮速数据一半新一半旧。 */
static uint8_t parse_four(char *s, volatile int32_t *dst)  /* 接口用途：拆出一帧中的四路电机数据。 */
{
    char *p = s;  /* 设置p，取值为s。 */
    int32_t values[4];  /* 声明values[4]。 */
    int i;  /* 用整数记录当前处理到的下标。 */
    while (*p && *p != ':') p++;      /* 跳到冒号后 */
    if (*p == ':') p++;  /* 求出判断式，非零才执行分支，p加一。 */
    for (i = 0; i < 4; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        int64_t val = 0;  /* 清零或复位val。 */
        int8_t neg = 0;  /* 清零或复位neg。 */
        while (*p == ' ' || *p == '\t') p++;  /* 条件为真就重复，条件失效后退出循环。 */
        if (*p == '-' || *p == '+') { neg = *p == '-'; p++; }  /* 任一条件成立时，计算并保存neg，p加一。 */
        if (*p < '0' || *p > '9') return 0;  /* 任一条件成立时，返回0。 */
        while (*p >= '0' && *p <= '9') {  /* 条件为真就重复，条件失效后退出循环。 */
            val = val * 10 + (*p++ - '0');  /* 计算并保存val。 */
            if (val > 2147483647LL + neg) return 0;  /* 求出判断式，非零才执行分支，返回0。 */
        }
        values[i] = (int32_t)(neg ? -val : val);  /* 按条件选择两个候选值之一，写入values[i]。 */
        while (*p == ' ' || *p == '\t') p++;  /* 条件为真就重复，条件失效后退出循环。 */
        if (*p++ != (i == 3 ? '!' : ',')) return 0;  /* 求出判断式，非零才执行分支，返回0。 */
    }
    for (i = 0; i < 4; i++) dst[i] = values[i];  /* 按初值、继续条件和步进依次处理各项。 */
    return 1;  /* 返回1。 */
}

/* 固定帧头按ASCII字母忽略大小写。只有匹配完整协议名且四个计数
 * 全部解析成功，才承认本次编码器反馈。 */
static uint8_t encoder_header(const char *frame, const char *lower)  /* 接口用途：识别编码器报文开头。 */
{
    while (*lower) {  /* 条件为真就重复，条件失效后退出循环。 */
        char c = *frame++;  /* 计算并保存c。 */
        if (c >= 'A' && c <= 'Z') c += 'a' - 'A';  /* 所列条件同时成立时，c累加右侧增量。 */
        if (c != *lower++) return 0;  /* 求出判断式，非零才执行分支，返回0。 */
    }
    return 1;  /* 返回1。 */
}

/* ---------- 主循环调用：解析接收帧 ---------- */
void at8236_poll(void)  /* 接口用途：解析已收齐的驱动板数据帧。 */
{
    char frame[sizeof(rx_frames[0])];  /* 声明frame[sizeof(rx_frames[0])]。 */
    uint8_t n = 0;  /* 清零或复位n。 */
    /* 一次把队列里所有完整帧都解析掉：主循环被 OLED 等拖慢时也不会积压丢编码器帧。 */
    while (rx_read != rx_write && n < 8u) {  /* 条件为真就重复，条件失效后退出循环。 */
        /* 队列满时接收中断可推进读指针。先取走整帧，再在中断开放时
         * 解析；否则解析中的槽位可能已被覆盖，读指针还会被推进两次。 */
#ifndef CAR_HOST_REPLAY  /* 未定义此宏时才编译下文。 */
        uint32_t irq_state = __get_PRIMASK();  /* 计算并保存irq_state。 */
        __disable_irq();  /* 暂时屏蔽可屏蔽中断以保护共享数据。 */
#endif  /* 结束条件编译范围。 */
        __DMB();  /* 保证前面的数据写入先于索引发布。 */
        memcpy(frame, rx_frames[rx_read], sizeof(frame));  /* 按字节复制数据。 */
        rx_read = (rx_read + 1u) % 8u;  /* 取余，使索引或计数按周期回绕，写入接收队列读位置。 */
#ifndef CAR_HOST_REPLAY  /* 未定义此宏时才编译下文。 */
        __set_PRIMASK(irq_state);  /* 恢复进入临界区之前的中断状态。 */
#endif  /* 结束条件编译范围。 */
        /* 保存已结束的整帧供 ENC 查询。队列中的帧保证以零结尾。 */
        {
            unsigned i;  /* 声明i。 */
            for (i = 0; frame[i]; i++)  /* 按初值、继续条件和步进依次处理各项。 */
                last_reply[i] = (frame[i] >= 32 && frame[i] <= 126) ? frame[i] : '?';  /* 按条件选择两个候选值之一，写入last_reply[i]。 */
            last_reply[i] = 0;  /* 清零或复位last_reply[i]。 */
        }

        if (encoder_header(frame, "$motor_4ch_encoder_20ms:")) {  /* 求出判断式，非零才执行分支。 */
            parse_four(frame, s_encoder_20ms);  /* 拆出一帧中的四路电机数据。 */
        } else if (encoder_header(frame, "$motor_4ch_encoder_total:")) {  /* 前面分支未命中，求出判断式，非零才执行分支。 */
            if (parse_four(frame, s_encoder_total)) total_frame++;  /* 求出判断式，非零才执行分支，有效累计帧计数加一。 */
        }
        n++;  /* n加一。 */
    }
}

/* 串口一次收到一个字符。
 * 遇到 $ 开始新帧，遇到 ! 才交给主循环解析；
 * rx_write 与 rx_read 分别标记写入和读取的位置。 */
static void encoder_rx_byte(char c)  /* 接口用途：把新字节纳入编码器接收状态机。 */
{
    char *frame = rx_frames[rx_write];  /* 计算并保存帧。 */
    uint8_t next;  /* 声明下一索引或候选值。 */
    received_bytes++;  /* received_bytes加一。 */
    if (c == '$') rx_length = 0;  /* 求出判断式，非零才执行分支，清零或复位当前帧长度。 */
    else if (!rx_length) return;  /* 前面分支未命中，当前帧长度为零时，结束本次调用，控制权交还调用者。 */
    if (rx_length >= sizeof(rx_frames[0]) - 1u) {  /* 求出判断式，非零才执行分支。 */
        rx_length = 0;  /* 清零或复位当前帧长度。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    frame[rx_length++] = c;  /* frame[rx_length加一。 */
    if (c != '!') return;  /* 求出判断式，非零才执行分支，结束本次调用，控制权交还调用者。 */
    frame[rx_length] = '\0';  /* 计算并保存frame[rx_length]。 */
    rx_length = 0;  /* 清零或复位当前帧长度。 */
    next = (rx_write + 1u) % 8u;  /* 取余，使索引或计数按周期回绕，写入下一索引或候选值。 */
    __DMB();  /* 保证前面的数据写入先于索引发布。 */
    if (next == rx_read) {  /* 下一索引或候选值等于接收队列读位置时。 */
        /* 满队列时，后到的普通应答不能挤掉待解析的累计编码器帧。
         * 新的累计帧仍可替换最旧帧，让控制器尽快拿到新位置。 */
        if (!encoder_header(frame, "$motor_4ch_encoder_total:")) return;  /* 检查括号内判据的反向结果，结束本次调用，控制权交还调用者。 */
        rx_read = (rx_read + 1u) % 8u;  /* 取余，使索引或计数按周期回绕，写入接收队列读位置。 */
    }
    rx_write = next;  /* 设置接收队列写位置，取值为下一索引或候选值。 */
}

/* ---------- USART1 接收中断 ---------- */
void USART1_IRQHandler(void)  /* 接口用途：响应USART1硬件中断。 */
{
    uint32_t status = AT8236_USART->SR;  /* 设置status，取值为状态寄存器。 */
    if (status & (USART_SR_RXNE | USART_SR_ORE)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
        char c = (char)AT8236_USART->DR;  /* 计算并保存c。 */
        if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
            receive_errors++;  /* receive_errors加一。 */
            rx_length = 0;  /* 清零或复位当前帧长度。 */
        }
        else encoder_rx_byte(c);  /* 前面分支未命中，把新字节纳入编码器接收状态机。 */
    }
}
