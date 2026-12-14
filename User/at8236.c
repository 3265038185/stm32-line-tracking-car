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
#include <string.h>
#include "at8236.h"
#include "car_config.h"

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
static char rx_frames[8][80];
static volatile uint8_t rx_read, rx_write;
static uint8_t rx_length;
static volatile uint32_t received_bytes, receive_errors;
static uint32_t encoder_requests;
static char last_reply[sizeof(rx_frames[0])];

uint32_t at8236_rx_bytes(void) { return received_bytes; }
uint32_t at8236_rx_errors(void) { return receive_errors; }
uint32_t at8236_requests(void) { return encoder_requests; }
const char *at8236_last_reply(void) { return last_reply; }

/*
 * AT8236 在接收设置命令后需要一点处理时间。
 * 这里在初始化阶段使用忙等待，不依赖 SysTick，因为 at8236_init()
 * 发生在系统节拍初始化之前。
 */
static void at8236_delay_ms(uint32_t ms)
{
    volatile uint32_t i;
    while (ms--) {
        for (i = 0; i < 9000u; i++) {
            __NOP();
        }
    }
}

/* USART1 接收在中断里写入缓冲区，主循环 at8236_poll() 负责解析，
 * 两边共享的状态必须使用 volatile，避免编译器优化掉检查。 */

/* ---------- USART1 发送 ---------- */
/* 轮速指令和查询共用一个 DMA 缓冲。主循环仅在空闲时追加查询。 */
uint8_t at8236_tx_ready(void)
{
#ifndef CAR_HOST_REPLAY
    return !DMA1_Channel4->CNDTR || (DMA1->ISR & DMA_ISR_TEIF4);
#else
    return 1;
#endif
}

static void at8236_send_str(const char *s)
{
#ifndef CAR_HOST_REPLAY
    /* USART1_TX uses DMA1 channel 4. Keep the frame alive after the caller returns.
     * Back-to-back commands wait for the previous transfer only, preserving order. */
    static unsigned char tx_frame[80];
    size_t length = strlen(s);
    while (length) {
        size_t chunk = length > sizeof(tx_frame) ? sizeof(tx_frame) : length;
        while (!at8236_tx_ready()) {}
        DMA1_Channel4->CCR = 0;
        DMA1->IFCR = DMA_IFCR_CGIF4;
        memcpy(tx_frame,s,chunk);
        DMA1_Channel4->CMAR = (uint32_t)tx_frame;
        DMA1_Channel4->CPAR = (uint32_t)&AT8236_USART->DR;
        DMA1_Channel4->CNDTR = chunk;
        DMA1_Channel4->CCR = DMA_CCR1_MINC | DMA_CCR1_DIR | DMA_CCR1_EN;
        length -= chunk;
        s += chunk;
    }
#else
    while (*s) {
        while (USART_GetFlagStatus(AT8236_USART, USART_FLAG_TXE) == RESET);
        USART_SendData(AT8236_USART, (uint16_t)(*s++));
    }
#endif
}

/* 速度 -1000~1000 → "-1.000"~"1.000"，保留千分位以支持平滑升降速。 */
static char *fmt_speed(char *dst, int16_t v)
{
    int32_t n = v;
    if (n < 0) { *dst++ = '-'; n = -n; }
    if (n > 1000) n = 1000;
    *dst++ = (char)('0' + n / 1000);            /* 整数位 0/1 */
    *dst++ = '.';
    *dst++ = (char)('0' + (n % 1000) / 100);    /* 十分位 */
    *dst++ = (char)('0' + (n % 100) / 10);      /* 百分位 */
    *dst++ = (char)('0' + n % 10);             /* 千分位，避免小目标截断成0 */
    *dst = '\0';
    return dst;
}

/* 无符号整数转字符串，返回结尾指针 */
#if AT8236_WRITE_CONFIG_ON_BOOT
static char *fmt_uint(char *dst, uint32_t n)
{
    char tmp[12];
    uint8_t i = 0;
    if (n == 0) tmp[i++] = '0';
    while (n) { tmp[i++] = (char)('0' + (n % 10)); n /= 10; }
    while (i > 0) *dst++ = tmp[--i];
    return dst;
}
#endif

/* ---------- 初始化 ---------- */
void at8236_init(void)
{
    GPIO_InitTypeDef  g;
    USART_InitTypeDef u;
    NVIC_InitTypeDef  nv;
    uint16_t boot_repeat;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO | RCC_APB2Periph_USART1, ENABLE);

    /*
     * PA9 = USART1_TX：接 AT8236 的 RX；
     * PA10 = USART1_RX：接 AT8236 的 TX；
     * 两块板必须共地，串口电平必须是 3.3 V 兼容电平。
     */
    GPIO_StructInit(&g);
    g.GPIO_Pin   = AT8236_TX_PIN;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(AT8236_PORT, &g);

    g.GPIO_Pin  = AT8236_RX_PIN;
    g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(AT8236_PORT, &g);

    USART_StructInit(&u);
    u.USART_BaudRate            = AT8236_BAUD;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(AT8236_USART, &u);
    USART_Cmd(AT8236_USART, ENABLE);
#ifndef CAR_HOST_REPLAY
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);
    USART_DMACmd(AT8236_USART, USART_DMAReq_Tx, ENABLE);
#endif

    /*
     * 立刻清除驱动板可能保留的上一条速度命令。
     * 这条命令必须放在初始化延时和电机参数配置之前，
     * 避免单片机重新上电时电机先按旧目标速度转动。
     */
    /* 驱动板冷启动时可能尚未接收串口，不能只发一次停车。
     * 此等待为启动容忍时间，并非已经收到板端就绪确认。
     * 不更改板端参数，也不假设参数断电后一定保存。 */
    for (boot_repeat = 0; boot_repeat < AT8236_BOOT_STOP_REPEATS; boot_repeat++) {
        at8236_send_str("$Car:0.00,0.00,0.00,0.00!");
        at8236_delay_ms(100u);
    }

    /* 接收中断 */
    /* CR1.RXNEIE 允许收到字节时发出中断请求；NVIC 也须使能对应 IRQ。观察接收请看软件统计，读取 DR 会取走字节。 */
    USART_ITConfig(AT8236_USART, USART_IT_RXNE, ENABLE);
    nv.NVIC_IRQChannel = USART1_IRQn;
    nv.NVIC_IRQChannelPreemptionPriority = 1;
    nv.NVIC_IRQChannelSubPriority = 1;
    nv.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nv);

    /* 发送初始化命令：电机类型 + 里程参数（轮径cm,环线数,减速比） */
#if AT8236_WRITE_CONFIG_ON_BOOT
    {
        char cmd[40];
        char *p = cmd;
        *p++ = '$'; *p++ = 'M'; *p++ = 'O'; *p++ = 'T'; *p++ = 'O'; *p++ = 'R';
        *p++ = '_'; *p++ = '4'; *p++ = 'C'; *p++ = 'H'; *p++ = '_'; *p++ = 'S';
        *p++ = 'E'; *p++ = 'T'; *p++ = ':';
        p = fmt_uint(p, AT8236_MOTOR_TYPE);
        *p++ = '!'; *p = '\0';
        at8236_send_str(cmd);
        at8236_delay_ms(50u);

        /*
         * 只有确认本车编码器反馈方向后才允许写入，不能照搬例程极性。
         * 资料例程发送的命令名称为 ENCPDER_POLARITY（板端协议拼写如此）。
         */
        p = cmd;
        *p++ = '$'; *p++ = 'M'; *p++ = 'O'; *p++ = 'T'; *p++ = 'O'; *p++ = 'R';
        *p++ = '_'; *p++ = '4'; *p++ = 'C'; *p++ = 'H'; *p++ = '_'; *p++ = 'S';
        *p++ = 'E'; *p++ = 'T'; *p++ = '_'; *p++ = 'E'; *p++ = 'N'; *p++ = 'C';
        *p++ = 'P'; *p++ = 'D'; *p++ = 'E'; *p++ = 'R'; *p++ = '_';
        *p++ = 'P'; *p++ = 'O'; *p++ = 'L'; *p++ = 'A'; *p++ = 'R';
        *p++ = 'I'; *p++ = 'T'; *p++ = 'Y'; *p++ = ':';
        p = fmt_uint(p, AT8236_ENCODER_POLARITY);
        *p++ = '!'; *p = '\0';
        at8236_send_str(cmd);
        at8236_delay_ms(50u);

        p = cmd;
        *p++ = '$'; *p++ = 'M'; *p++ = 'O'; *p++ = 'T'; *p++ = 'O'; *p++ = 'R';
        *p++ = '_'; *p++ = 'P'; *p++ = 'A'; *p++ = 'R'; *p++ = 'A'; *p++ = 'M'; *p++ = ':';
        p = fmt_uint(p, AT8236_WHEEL_DIAM_CM);   *p++ = ',';
        p = fmt_uint(p, AT8236_ENCODER_LINES);   *p++ = ',';
        p = fmt_uint(p, AT8236_GEAR_RATIO);
        *p++ = '!'; *p = '\0';
        at8236_send_str(cmd);
        at8236_delay_ms(50u);
    }

#endif
    /* 启动等待结束后再次停车；默认不发送任何参数设置命令。 */
    at8236_send_str("$Car:0.00,0.00,0.00,0.00!");
}

/* ---------- 发送四通道命令 ----------
 * cmd_name 可以是 "$Car" 或 "$Car_Pwm"；
 * ch[0]~ch[3] 依次对应 AT8236 的 A、B、C、D 通道。 */
static void at8236_send_4ch(const char *cmd_name, const int16_t *ch)
{
    char cmd[48];
    char *p = cmd;
    int i;

    while (*cmd_name) *p++ = *cmd_name++;
    *p++ = ':';
    for (i = 0; i < 4; i++) {
        p = fmt_speed(p, ch[i]);
        if (i < 3) *p++ = ',';
    }
    *p++ = '!'; *p = '\0';
    at8236_send_str(cmd);
}

/* ---------- 设置四轮闭环速度 ----------
 * left/right 是经过差速增益及平滑后的左右目标速度。
 * A=后右、B=后左、C=前右、D=前左，方向符号在 car_config.h 中校正。 */
void at8236_set_speed_all(int16_t left, int16_t right)
{
    at8236_set_axles(left, right, left, right);
}

/* 所有通道使用同一最终限幅，包括测试入口给出的独立轴目标。 */
static int16_t limit_wheel_speed(int16_t speed)
{
    if (speed > DRIVER_COMMAND_LIMIT) return DRIVER_COMMAND_LIMIT;
    if (speed < -DRIVER_COMMAND_LIMIT) return -DRIVER_COMMAND_LIMIT;
    return speed;
}

void at8236_set_axles(int16_t left, int16_t right, int16_t rear_left, int16_t rear_right)
{
    int16_t ch[4] = {0, 0, 0, 0};

    /*
     * 最终输出保护：无论上层传入什么数值，发给 AT8236 的每侧目标
     * 速度都不能超过循迹安全上限。该限幅位于串口命令组装之前，
     * 因此可以防止重启瞬间、PID 瞬态或调用者计算错误导致高速。
     */

    /* 主控制器已对两轴统一放大差速并平滑；这里仅映射实际通道。 */
    ch[AT8236_CH_FL] = limit_wheel_speed(left) * AT8236_FL_SIGN;
    ch[AT8236_CH_FR] = limit_wheel_speed(right) * AT8236_FR_SIGN;
    ch[AT8236_CH_RL] = limit_wheel_speed(rear_left) * AT8236_RL_SIGN;
    ch[AT8236_CH_RR] = limit_wheel_speed(rear_right) * AT8236_RR_SIGN;
    at8236_send_4ch("$Car", ch);
}

/* 测试用：只给前轮两个编码器电机施加开环 PWM，后轮保持 0。 */
void at8236_set_pwm_front(int16_t left, int16_t right)
{
    int16_t arr[4] = {0, 0, 0, 0};
    arr[AT8236_CH_FL] = left;
    arr[AT8236_CH_FR] = right;
    at8236_send_4ch("$Car_Pwm", arr);
}

/* ---------- 读累计编码器 ---------- */
void at8236_read_encoder(void)
{
    encoder_requests++;
    /* 主循环每 100 ms 调用一次，随后由 USART1 接收中断收帧。 */
    at8236_send_str("$MOTOR_4CH_READ:encoder_total!");
}

/* ---------- 读 20ms 计数（=速度） ---------- */
void at8236_read_encoder_20ms(void)
{
    at8236_send_str("$MOTOR_4CH_READ:encoder_20ms!");
}

int32_t at8236_encoder_total(int ch)
{
    if (ch < 0 || ch > 3) return 0;
    return s_encoder_total[ch];
}

int32_t at8236_encoder_20ms(int ch)
{
    if (ch < 0 || ch > 3) return 0;
    return s_encoder_20ms[ch];
}

/* ---------- 解析返回帧 "....:a,b,c,d!" ---------- */
static uint32_t total_frame;

uint32_t at8236_encoder_frame(void) { return total_frame; }

/* s 指向一整条回复，dst 用于接收 A、B、C、D 四个数值。
 * 先在临时数组解析，直到第四个数和结束符也正确才一起写入，避免轮速数据一半新一半旧。 */
static uint8_t parse_four(char *s, volatile int32_t *dst)
{
    char *p = s;
    int32_t values[4];
    int i;
    while (*p && *p != ':') p++;      /* 跳到冒号后 */
    if (*p == ':') p++;
    for (i = 0; i < 4; i++) {
        int64_t val = 0;
        int8_t neg = 0;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '-' || *p == '+') { neg = *p == '-'; p++; }
        if (*p < '0' || *p > '9') return 0;
        while (*p >= '0' && *p <= '9') {
            val = val * 10 + (*p++ - '0');
            if (val > 2147483647LL + neg) return 0;
        }
        values[i] = (int32_t)(neg ? -val : val);
        while (*p == ' ' || *p == '\t') p++;
        if (*p++ != (i == 3 ? '!' : ',')) return 0;
    }
    for (i = 0; i < 4; i++) dst[i] = values[i];
    return 1;
}

/* 固定帧头按ASCII字母忽略大小写。只有匹配完整协议名且四个计数
 * 全部解析成功，才承认本次编码器反馈。 */
static uint8_t encoder_header(const char *frame, const char *lower)
{
    while (*lower) {
        char c = *frame++;
        if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
        if (c != *lower++) return 0;
    }
    return 1;
}

/* ---------- 主循环调用：解析接收帧 ---------- */
void at8236_poll(void)
{
    char frame[sizeof(rx_frames[0])];
    uint8_t n = 0;
    /* 一次把队列里所有完整帧都解析掉：主循环被 OLED 等拖慢时也不会积压丢编码器帧。 */
    while (rx_read != rx_write && n < 8u) {
        /* 队列满时接收中断可推进读指针。先取走整帧，再在中断开放时
         * 解析；否则解析中的槽位可能已被覆盖，读指针还会被推进两次。 */
#ifndef CAR_HOST_REPLAY
        uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
#endif
        __DMB();
        memcpy(frame, rx_frames[rx_read], sizeof(frame));
        rx_read = (rx_read + 1u) % 8u;
#ifndef CAR_HOST_REPLAY
        __set_PRIMASK(irq_state);
#endif
        /* 保存已结束的整帧供 ENC 查询。队列中的帧保证以零结尾。 */
        {
            unsigned i;
            for (i = 0; frame[i]; i++)
                last_reply[i] = (frame[i] >= 32 && frame[i] <= 126) ? frame[i] : '?';
            last_reply[i] = 0;
        }

        if (encoder_header(frame, "$motor_4ch_encoder_20ms:")) {
            parse_four(frame, s_encoder_20ms);
        } else if (encoder_header(frame, "$motor_4ch_encoder_total:")) {
            if (parse_four(frame, s_encoder_total)) total_frame++;
        }
        n++;
    }
}

/* 串口一次收到一个字符。
 * 遇到 $ 开始新帧，遇到 ! 才交给主循环解析；
 * rx_write 与 rx_read 分别标记写入和读取的位置。 */
static void encoder_rx_byte(char c)
{
    char *frame = rx_frames[rx_write];
    uint8_t next;
    received_bytes++;
    if (c == '$') rx_length = 0;
    else if (!rx_length) return;
    if (rx_length >= sizeof(rx_frames[0]) - 1u) {
        rx_length = 0;
        return;
    }
    frame[rx_length++] = c;
    if (c != '!') return;
    frame[rx_length] = '\0';
    rx_length = 0;
    next = (rx_write + 1u) % 8u;
    __DMB();
    if (next == rx_read) {
        /* 满队列时，后到的普通应答不能挤掉待解析的累计编码器帧。
         * 新的累计帧仍可替换最旧帧，让控制器尽快拿到新位置。 */
        if (!encoder_header(frame, "$motor_4ch_encoder_total:")) return;
        rx_read = (rx_read + 1u) % 8u;
    }
    rx_write = next;
}

/* ---------- USART1 接收中断 ---------- */
void USART1_IRQHandler(void)
{
    uint32_t status = AT8236_USART->SR;
    if (status & (USART_SR_RXNE | USART_SR_ORE)) {
        char c = (char)AT8236_USART->DR;
        if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
            receive_errors++;
            rx_length = 0;
        }
        else encoder_rx_byte(c);
    }
}
