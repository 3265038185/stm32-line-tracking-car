/**
 ******************************************************************************
 * @file    bluetooth.c
 * @brief   USB-TTL/HC-05 USART3（PB10=TX/PB11=RX），115200 8N1。
 *
 * 命令格式（每条命令最后按回车或换行）：
 *   KP=180    修改比例增益 Q8 原始值
 *   KI=0      修改积分增益 Q8 原始值
 *   KD=80     修改微分增益 Q8 原始值
 *   GET       读取当前参数
 *   RESET     恢复 car_config.h 中的默认参数
 *
 * 实际增益 = Q8 原始值 / 256。例如 KP=180 时实际 Kp=0.703125。
 */
/* 初学者导读
 * 该文件服务 USART3。用 USB-TTL 时仍执行这里的代码。收到一行参数后只更新 RAM 中的控制器；断电后用 car_config.h 初始化。查看编码器通信故障时要区分电脑端 USART3 和驱动板端 USART1。
 */
#include "bluetooth.h"
#include "car_config.h"
#include "main.h"
#include <string.h>

static uint32_t tx_dropped;
static uint8_t dump_requested;
static uint8_t sonar_monitor; /* 只切换实时串口输出，复位后默认五列循迹 */
/* 复制并清除待处理标志，使同一条回放命令只执行一次。
 * 硬件用 USB 转 TTL 时也走这条 USART3 通路。 */
uint8_t bluetooth_take_dump_request(void)
{
    uint8_t pending = dump_requested;
    dump_requested = 0;
    return pending;
}

/* 中断只收集完整行。主循环处理命令时，串口仍可接收下一行。 */
static char s_lines[8][32];
static volatile uint8_t s_read, s_write;
static uint8_t s_cmd_len;
static uint8_t s_bad_line;

/* p 指向命令中的数字字符，返回解析得到的整数，*ok 指出是否成功。
 * 调用者可据此区分合法的数值 0 和无效输入。 */
static int32_t parse_int(const char *p, uint8_t *ok)
{
    int32_t sign = 1;
    int32_t value = 0;
    uint8_t has_digit = 0;
    if (*p == '-') { sign = -1; p++; }
    while (*p >= '0' && *p <= '9') {
        /* 增益最终限在 ±2000；达到上限后只检查后续字符，避免长数字溢出。 */
        if (value < 2000) {
            value = value * 10 + (*p - '0');
            if (value > 2000) value = 2000;
        }
        has_digit = 1;
        p++;
    }
    *ok = has_digit && *p == '\0';
    return sign * value;
}

static void bluetooth_send_signed(int32_t value);

static void bluetooth_report(void)
{
    bluetooth_send_str("KP="); bluetooth_send_signed(g_car.pid.kp_q8);
    bluetooth_send_str(" KI="); bluetooth_send_signed(g_car.pid.ki_q8);
    bluetooth_send_str(" KD="); bluetooth_send_signed(g_car.pid.kd_q8);
    bluetooth_send_str("\r\n");
}

void bluetooth_report_side(int16_t cm)
{
    if (!sonar_monitor || cm <= 0) return;
    bluetooth_send_str("SIDE=");
    bluetooth_send_num((uint32_t)cm);
    bluetooth_send_str("\r\n");
}

void bluetooth_report_sweep(int16_t cm, uint8_t deg)
{
    if (!sonar_monitor) return;
    bluetooth_send_str("SWEEP MIN=");
    bluetooth_send_num(cm > 0 ? (uint32_t)cm : 0u);
    bluetooth_send_str(" AT=");
    bluetooth_send_num(deg);
    bluetooth_send_str("\r\n");
}

static void report_sonar(void)
{
    bluetooth_send_str("CM=");
    bluetooth_send_num(ultrasonic_get_distance_cm());
    bluetooth_send_str(" STATE=");
    bluetooth_send_num(g_car.avoid.state);
    bluetooth_send_str(" DONE=");
    bluetooth_send_num(g_car.avoid.completed);
    if (g_car.avoid.state == AVOID_FAILED) {
        bluetooth_send_str(" AT=");
        bluetooth_send_num(g_car.avoid.failed_stage);
        bluetooth_send_str(" WHY=");
        bluetooth_send_str(g_car.avoid.failure);
        bluetooth_send_str(" MS=");
        bluetooth_send_num(g_car.avoid.diagnostic_age_ms);
        bluetooth_send_str(" FRONT=");
        bluetooth_send_num(g_car.avoid.diagnostic_front);
    }
    bluetooth_send_str("\r\n");
}

/* 返回1时占用这一帧的实时串口输出；调用方仍按原周期写车载记录。 */
uint8_t bluetooth_monitor_sonar(uint32_t tick)
{
    static uint32_t last_tick;
    if (!sonar_monitor) {
        last_tick = tick;
        return 0;
    }
    if (tick - last_tick >= 500u / CONTROL_PERIOD_MS) {
        last_tick = tick;
        report_sonar();
    }
    return 1;
}

static void bluetooth_command(char *cmd)
{
    uint8_t ok = 0;
    int32_t value;

    if (strcmp(cmd, "DUMP") == 0 || strcmp(cmd, "TRACE") == 0) {
        dump_requested = (cmd[0] == 'T') ? 2u : 1u;
        return;
    }
    if (strcmp(cmd, "TIMING") == 0) {
        bluetooth_send_str("MAX_US="); bluetooth_send_num(g_car.max_control_us);
        bluetooth_send_str(" MISS="); bluetooth_send_num(g_car.missed_ticks);
        bluetooth_send_str(" TX_DROP="); bluetooth_send_num(tx_dropped);
        bluetooth_send_str("\r\n");
        return;
    }
    if (strcmp(cmd, "SONAR ON") == 0) {
        sonar_monitor = 1;
        report_sonar();
        return;
    }
    if (strcmp(cmd, "SONAR OFF") == 0) {
        sonar_monitor = 0;
        bluetooth_send_str("SONAR OFF\r\n");
        return;
    }
    if (strcmp(cmd, "SONAR") == 0) {
        report_sonar();
        return;
    }
    if (strcmp(cmd, "SCAN") == 0) {
        /* 云台扫线会转动超声波方向，行驶中禁止，避免干扰避障。 */
        if (servo_scan_active()) bluetooth_send_str("SCAN BUSY\r\n");
        else if (g_car.track.state == RUN_LINEFOLLOW) bluetooth_send_str("SCAN RUNNING\r\n");
        else { servo_scan_request(); bluetooth_send_str("SCAN START\r\n"); }
        return;
    }
    if (strncmp(cmd, "SERVO=", 6) == 0) {
        value = parse_int(cmd + 6, &ok);
        if (ok && value >= 0 && value <= 180) {
            servo_set_angle((uint8_t)value);
            bluetooth_send_str("SERVO=");
            bluetooth_send_num((uint32_t)value);
            bluetooth_send_str("\r\n");
        } else {
            bluetooth_send_str("ERR\r\n");
        }
        return;
    }
    if (strcmp(cmd, "ENC") == 0) {
        bluetooth_send_str("REQ="); bluetooth_send_num(at8236_requests());
        bluetooth_send_str(" RX="); bluetooth_send_num(at8236_rx_bytes());
        bluetooth_send_str(" ERR="); bluetooth_send_num(at8236_rx_errors());
        bluetooth_send_str(" TOTAL="); bluetooth_send_num(at8236_encoder_frame());
        bluetooth_send_str(" LAST="); bluetooth_send_str(at8236_last_reply());
        bluetooth_send_str("\r\n");
        return;
    }
    if (strcmp(cmd, "PATH") == 0) {
        bluetooth_send_str("ENC_FRAMES=");
        bluetooth_send_num(at8236_encoder_frame());
        bluetooth_send_str(" PATH_MATCHES=");
        bluetooth_send_num(g_car.path_matches);
        bluetooth_send_str(" PATH_RESUMED=");
        bluetooth_send_num(g_car.path_resumed);
        bluetooth_send_str("\r\n");
        return;
    }
    if (strcmp(cmd, "MID") == 0) {
        bluetooth_send_str("MID=");
        bluetooth_send_num(mid_mask);
        bluetooth_send_str("\r\n");
        return;
    }

    if (cmd[0] == 'K' && cmd[1] == 'P' && cmd[2] == '=') {
        value = parse_int(cmd + 3, &ok);
        if (ok) { g_car.pid.kp_q8 = (int16_t)value; g_car.pid.i_sum = 0; }
    } else if (cmd[0] == 'K' && cmd[1] == 'I' && cmd[2] == '=') {
        value = parse_int(cmd + 3, &ok);
        if (ok) { g_car.pid.ki_q8 = (int16_t)value; g_car.pid.i_sum = 0; }
    } else if (cmd[0] == 'K' && cmd[1] == 'D' && cmd[2] == '=') {
        value = parse_int(cmd + 3, &ok);
        if (ok) { g_car.pid.kd_q8 = (int16_t)value; g_car.pid.output_last = 0; }
    } else if (cmd[0] == 'G' && cmd[1] == 'E' && cmd[2] == 'T' && cmd[3] == '\0') {
        bluetooth_report();
        return;
    } else if (cmd[0] == 'R' && cmd[1] == 'E' && cmd[2] == 'S' && cmd[3] == 'E' &&
               cmd[4] == 'T' && cmd[5] == '\0') {
        pid_init(&g_car.pid);
        bluetooth_report();
        return;
    } else {
        bluetooth_send_str("ERR\r\n");
        return;
    }

    if (ok) bluetooth_report();
    else    bluetooth_send_str("ERR\r\n");
}

void bluetooth_init(void)
{
    GPIO_InitTypeDef  g;
    USART_InitTypeDef usart;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /* STM32 TX 接 HC-05 RX；STM32 RX 接 HC-05 TX；两者必须共地。 */
    GPIO_StructInit(&g);
    g.GPIO_Pin = BT_TX_PIN; g.GPIO_Mode = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BT_PORT, &g);
    g.GPIO_Pin = BT_RX_PIN; g.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(BT_PORT, &g);

    USART_StructInit(&usart);
    usart.USART_BaudRate = BT_BAUD;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(BT_USART, &usart);
    USART_Cmd(BT_USART, ENABLE);
    NVIC_SetPriority(USART3_IRQn, 5u);
    NVIC_EnableIRQ(USART3_IRQn);
    USART_ITConfig(BT_USART, USART_IT_RXNE, ENABLE);
}

/* 主循环写一行，USART3 的 TXE 中断每次取一个字节。
 * 索引为 uint8_t，255 加一自然回到 0。空一格区分队列满与空。
 * pending 是正在拼接的一行，published 之前才允许中断读取。
 * 堵塞时放弃整行，不向 VOFA+ 输出缺字段的半帧。 */
static uint8_t tx_bytes[256];
static volatile uint8_t tx_read, tx_published;
static uint8_t tx_pending, tx_overflow;

static void tx_ready(void)
{
    if (tx_read != tx_published) {
        USART_SendData(BT_USART, tx_bytes[tx_read]);
        tx_read++;
    }
    if (tx_read == tx_published) USART_ITConfig(BT_USART, USART_IT_TXE, DISABLE);
}

void bluetooth_send_str(const char *s)
{
    while (*s) {
        uint8_t c = (uint8_t)*s++;
        uint8_t next = (uint8_t)(tx_pending + 1u);
        if (next == tx_read) tx_overflow = 1;
        if (!tx_overflow) {
            tx_bytes[tx_pending] = c;
            tx_pending = next;
        }
        if (c != '\n') continue;
        if (tx_overflow) {
            tx_pending = tx_published;
            tx_overflow = 0;
            tx_dropped++;
        } else {
            __DMB();
            tx_published = tx_pending;
            USART_ITConfig(BT_USART, USART_IT_TXE, ENABLE);
        }
    }
}

/* 仅供已停轮的独立阶跃试验导出长 CSV，行驶中的遥测禁止等待。 */
uint8_t bluetooth_tx_empty(void)
{
    return tx_read == tx_published;
}

void bluetooth_send_num(uint32_t n)
{
    char buf[11];
    char *p = buf + 10;
    *p = '\0';
    if (n == 0) *--p = '0';
    else while (n && p > buf) { *--p = (char)('0' + (n % 10)); n /= 10; }
    bluetooth_send_str(p);
}

/* 发送有符号十进制整数，适合 FireWater 的负误差和负转向量。 */
static void bluetooth_send_signed(int32_t value)
{
    if (value < 0) bluetooth_send_str("-");
    bluetooth_send_num(value < 0 ? 0u - (uint32_t)value : (uint32_t)value);
}

/*
 * FireWater 数据帧：
 *   error,steer,base,left_cmd,right_cmd\r\n
 * 每个字段都是一个通道，VOFA+ 选择 FireWater 后可直接绘图。
 * 主循环每 20 ms 提交一次，发送由中断完成。
 */
void bluetooth_send_firewater(int32_t error, int32_t steer,
                              int32_t base, int32_t left_cmd,
                              int32_t right_cmd)
{
    bluetooth_send_signed(error);     bluetooth_send_str(",");
    bluetooth_send_signed(steer);     bluetooth_send_str(",");
    bluetooth_send_signed(base);      bluetooth_send_str(",");
    bluetooth_send_signed(left_cmd);  bluetooth_send_str(",");
    bluetooth_send_signed(right_cmd); bluetooth_send_str("\r\n");
}

void USART3_IRQHandler(void)
{
    uint32_t status = BT_USART->SR;
    if ((status & USART_SR_TXE) && (BT_USART->CR1 & USART_CR1_TXEIE)) tx_ready();
    if (status & (USART_SR_RXNE | USART_SR_ORE)) {
        char c = (char)BT_USART->DR; /* 先读SR再读DR，清除溢出状态 */
        if (status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE)) s_bad_line = 1;
        if (c == '\r' || c == '\n') {
            uint8_t next = (uint8_t)((s_write + 1u) % 8u);
            if (s_cmd_len && !s_bad_line && next != s_read) {
                s_lines[s_write][s_cmd_len] = '\0';
                __DMB();
                s_write = next;
            }
            s_cmd_len = 0;
            s_bad_line = 0;
        } else if (s_cmd_len < sizeof(s_lines[0]) - 1u) {
            s_lines[s_write][s_cmd_len++] = c;
        } else {
            s_bad_line = 1;
        }
    }
}

void bluetooth_poll(void)
{
    /* 每次最多处理一条，给10ms控制循环留出运行时间。 */
    if (s_read != s_write) {
        __DMB();
        bluetooth_command(s_lines[s_read]);
        s_read = (uint8_t)((s_read + 1u) % 8u);
    }
    /* 云台扫描完成一次，主动上报最近距离及角度。 */
    if (servo_scan_take_done()) {
        bluetooth_send_str("SCAN MIN=");
        bluetooth_send_num(servo_scan_min_cm());
        bluetooth_send_str(" AT=");
        bluetooth_send_num(servo_scan_min_deg());
        bluetooth_send_str("\r\n");
    }
    /* 行驶中右侧雷达每看一次，上报该方向的距离。 */
    if (servo_radar_take_done()) {
        bluetooth_send_str("RADAR MIN=");
        bluetooth_send_num(servo_radar_min_cm());
        bluetooth_send_str(" AT=");
        bluetooth_send_num(servo_radar_min_deg());
        bluetooth_send_str("\r\n");
    }
}
