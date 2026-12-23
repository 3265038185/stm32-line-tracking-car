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
 *   MOTION    查询本次运行中最大的轮令变化及所在路段，不改变控制状态
 *   RESET     恢复 car_config.h 中的默认参数
 *
 * 实际增益 = Q8 原始值 / 256。例如 KP=180 时实际 Kp=0.703125。
 */
/* 初学者导读
 * 该文件服务 USART3。用 USB-TTL 时仍执行这里的代码。收到一行参数后只更新 RAM 中的控制器；断电后用 car_config.h 初始化。查看编码器通信故障时要区分电脑端 USART3 和驱动板端 USART1。
 */
#include "bluetooth.h"  /* 引入bluetooth.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */
#include "main.h"  /* 引入main.h中的接口与类型。 */
#include <string.h>  /* 引入string.h中的接口与类型。 */

static uint32_t tx_dropped;  /* 跨调用保留tx_dropped。 */
static uint8_t dump_requested;  /* 跨调用保留dump_requested。 */
static uint8_t sonar_monitor; /* 只切换实时串口输出，复位后默认五列循迹 */
/* 复制并清除待处理标志，使同一条回放命令只执行一次。
 * 硬件用 USB 转 TTL 时也走这条 USART3 通路。 */
uint8_t bluetooth_take_dump_request(void)  /* 接口用途：处理调试串口 bluetooth_take_dump_request。 */
{
    uint8_t pending = dump_requested;  /* 设置待处理，取值为dump_requested。 */
    dump_requested = 0;  /* 清零或复位dump_requested。 */
    return pending;  /* 返回待处理。 */
}

/* 中断只收集完整行。主循环处理命令时，串口仍可接收下一行。 */
static char s_lines[8][32];  /* 跨调用保留s_lines[8][32]。 */
static volatile uint8_t s_read, s_write;  /* 跨调用保留读位置、写位置。 */
static uint8_t s_cmd_len;  /* 跨调用保留s_cmd_len。 */
static uint8_t s_bad_line;  /* 跨调用保留s_bad_line。 */

/* p 指向命令中的数字字符，返回解析得到的整数，*ok 指出是否成功。
 * 调用者可据此区分合法的数值 0 和无效输入。 */
static int32_t parse_int(const char *p, uint8_t *ok)  /* 接口用途：把命令中的数字字符转为整数。 */
{
    int32_t sign = 1;  /* 将方向符号置为1。 */
    int32_t value = 0;  /* 清零或复位数值。 */
    uint8_t has_digit = 0;  /* 清零或复位has_digit。 */
    if (*p == '-') { sign = -1; p++; }  /* 求出判断式，非零才执行分支，计算并保存方向符号，p加一。 */
    while (*p >= '0' && *p <= '9') {  /* 条件为真就重复，条件失效后退出循环。 */
        /* 增益最终限在 ±2000；达到上限后只检查后续字符，避免长数字溢出。 */
        if (value < 2000) {  /* 数值小于2000时。 */
            value = value * 10 + (*p - '0');  /* 计算并保存数值。 */
            if (value > 2000) value = 2000;  /* 数值超过2000时，设置数值，取值为2000。 */
        }
        has_digit = 1;  /* 将has_digit置为1。 */
        p++;  /* p加一。 */
    }
    *ok = has_digit && *p == '\0';  /* 计算并保存ok。 */
    return sign * value;  /* 恢复输入数字的正负号。 */
}

static void bluetooth_send_signed(int32_t value);  /* 接口用途：处理调试串口 bluetooth_send_signed。 */

static void bluetooth_report(void)  /* 接口用途：处理调试串口 bluetooth_report。 */
{
    bluetooth_send_str("KP="); bluetooth_send_signed(g_car.pid.kp_q8);  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_str(" KI="); bluetooth_send_signed(g_car.pid.ki_q8);  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_str(" KD="); bluetooth_send_signed(g_car.pid.kd_q8);  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
}

void bluetooth_report_side(int16_t cm)  /* 接口用途：处理调试串口 bluetooth_report_side。 */
{
    if (!sonar_monitor || cm <= 0) return;  /* 任一条件成立时，结束本次调用，控制权交还调用者。 */
    bluetooth_send_str("SIDE=");  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_num((uint32_t)cm);  /* 按十进制写入非负整数。 */
    bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
}

void bluetooth_report_sweep(int16_t cm, uint8_t deg)  /* 接口用途：处理调试串口 bluetooth_report_sweep。 */
{
    if (!sonar_monitor) return;  /* sonar_monitor为零时，结束本次调用，控制权交还调用者。 */
    bluetooth_send_str("SWEEP MIN=");  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_num(cm > 0 ? (uint32_t)cm : 0u);  /* 按十进制写入非负整数。 */
    bluetooth_send_str(" AT=");  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_num(deg);  /* 按十进制写入非负整数。 */
    bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
}

static void report_sonar(void)  /* 接口用途：报告超声距离和避障状态。 */
{
    bluetooth_send_str("CM=");  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_num(ultrasonic_get_distance_cm());  /* 按十进制写入非负整数。 */
    bluetooth_send_str(" STATE=");  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_num(g_car.avoid.state);  /* 按十进制写入非负整数。 */
    bluetooth_send_str(" DONE=");  /* 追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_num(g_car.avoid.completed);  /* 按十进制写入非负整数。 */
    if (g_car.avoid.state == AVOID_FAILED) {  /* 运行阶段等于故障停车时。 */
        bluetooth_send_str(" AT=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(g_car.avoid.failed_stage);  /* 按十进制写入非负整数。 */
        bluetooth_send_str(" WHY=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(g_car.avoid.failure);  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(" MS=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(g_car.avoid.diagnostic_age_ms);  /* 按十进制写入非负整数。 */
        bluetooth_send_str(" FRONT=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(g_car.avoid.diagnostic_front);  /* 按十进制写入非负整数。 */
    }
    bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
}

/* 返回1时占用这一帧的实时串口输出；调用方仍按原周期写车载记录。 */
uint8_t bluetooth_monitor_sonar(uint32_t tick)  /* 接口用途：处理调试串口 bluetooth_monitor_sonar。 */
{
    static uint32_t last_tick;  /* 跨调用保留上次时刻。 */
    if (!sonar_monitor) {  /* sonar_monitor为零时。 */
        last_tick = tick;  /* 设置上次时刻，取值为节拍编号。 */
        return 0;  /* 返回0。 */
    }
    if (tick - last_tick >= 500u / CONTROL_PERIOD_MS) {  /* 检查经过的节拍是否满足时间限制。 */
        last_tick = tick;  /* 设置上次时刻，取值为节拍编号。 */
        report_sonar();  /* 报告超声距离和避障状态。 */
    }
    return 1;  /* 返回1。 */
}

static void bluetooth_command(char *cmd)  /* 接口用途：处理调试串口 bluetooth_command。 */
{
    uint8_t ok = 0;  /* 清零或复位ok。 */
    int32_t value;  /* 声明数值。 */

    if (strcmp(cmd, "DUMP") == 0 || strcmp(cmd, "TRACE") == 0) {  /* 任一条件成立时。 */
        dump_requested = (cmd[0] == 'T') ? 2u : 1u;  /* 按条件选择两个候选值之一，写入dump_requested。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "MOTION") == 0) {
        /* 只按请求发送一行。正常行车仍用五列 FireWater 数据，不占用额外串口带宽。 */
        const motion_record_t *m = &g_car.motion;
        bluetooth_send_str("G="); bluetooth_send_num(g_car.pace.gain_milli);
        bluetooth_send_str(" STEP="); bluetooth_send_num(m->peak);
        bluetooth_send_str(" MS="); bluetooth_send_num(m->time_ms);
        bluetooth_send_str(" R="); bluetooth_send_num(m->route);
        bluetooth_send_str(" S="); bluetooth_send_num(m->avoid);
        bluetooth_send_str(" F="); bluetooth_send_num(m->front);
        bluetooth_send_str(" FROM="); bluetooth_send_signed(m->from_l);
        bluetooth_send_str(","); bluetooth_send_signed(m->from_r);
        bluetooth_send_str(" TO="); bluetooth_send_signed(m->to_l);
        bluetooth_send_str(","); bluetooth_send_signed(m->to_r);
        bluetooth_send_str(" STALE="); bluetooth_send_num(g_car.pace.stale_events);
        bluetooth_send_str(" MISS="); bluetooth_send_num(g_car.missed_ticks);
        bluetooth_send_str(" G_MS="); bluetooth_send_num(g_car.pace.first_gain_ms);  /* 上电后第一次完成车速标定的发车用时。 */
        bluetooth_send_str("\r\n");
        return;
    }
    if (strcmp(cmd, "TIMING") == 0) {  /* 求出判断式，非零才执行分支。 */
        bluetooth_send_str("MAX_US="); bluetooth_send_num(g_car.max_control_us);  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(" MISS="); bluetooth_send_num(g_car.missed_ticks);  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(" TX_DROP="); bluetooth_send_num(tx_dropped);  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "SONAR ON") == 0) {  /* 求出判断式，非零才执行分支。 */
        sonar_monitor = 1;  /* 将sonar_monitor置为1。 */
        report_sonar();  /* 报告超声距离和避障状态。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "SONAR OFF") == 0) {  /* 求出判断式，非零才执行分支。 */
        sonar_monitor = 0;  /* 清零或复位sonar_monitor。 */
        bluetooth_send_str("SONAR OFF\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "SONAR") == 0) {  /* 求出判断式，非零才执行分支。 */
        report_sonar();  /* 报告超声距离和避障状态。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "SCAN") == 0) {  /* 求出判断式，非零才执行分支。 */
        /* 云台扫线会转动超声波方向，行驶中禁止，避免干扰避障。 */
        if (servo_scan_active()) bluetooth_send_str("SCAN BUSY\r\n");  /* 求出判断式，非零才执行分支，追加串口文字，遇换行才提交整帧。 */
        else if (g_car.track.state == RUN_LINEFOLLOW) bluetooth_send_str("SCAN RUNNING\r\n");  /* 前面分支未命中，运行阶段等于正常循迹时，追加串口文字，遇换行才提交整帧。 */
        else { servo_scan_request(); bluetooth_send_str("SCAN START\r\n"); }  /* 前面分支未命中，控制舵机 servo_scan_request。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strncmp(cmd, "SERVO=", 6) == 0) {  /* 求出判断式，非零才执行分支。 */
        value = parse_int(cmd + 6, &ok);  /* 把命令中的数字字符转为整数，写入数值。 */
        if (ok && value >= 0 && value <= 180) {  /* 所列条件同时成立时。 */
            servo_set_angle((uint8_t)value);  /* 设置舵机目标角。 */
            bluetooth_send_str("SERVO=");  /* 追加串口文字，遇换行才提交整帧。 */
            bluetooth_send_num((uint32_t)value);  /* 按十进制写入非负整数。 */
            bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        } else {  /* 前面分支未命中。 */
            bluetooth_send_str("ERR\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        }
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "ENC") == 0) {  /* 求出判断式，非零才执行分支。 */
        bluetooth_send_str("REQ="); bluetooth_send_num(at8236_requests());  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(" RX="); bluetooth_send_num(at8236_rx_bytes());  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(" ERR="); bluetooth_send_num(at8236_rx_errors());  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(" TOTAL="); bluetooth_send_num(at8236_encoder_frame());  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str(" LAST="); bluetooth_send_str(at8236_last_reply());  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "PATH") == 0) {  /* 求出判断式，非零才执行分支。 */
        bluetooth_send_str("ENC_FRAMES=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(at8236_encoder_frame());  /* 按十进制写入非负整数。 */
        bluetooth_send_str(" PATH_MATCHES=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(g_car.path_matches);  /* 按十进制写入非负整数。 */
        bluetooth_send_str(" PATH_RESUMED=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(g_car.path_resumed);  /* 按十进制写入非负整数。 */
        bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }
    if (strcmp(cmd, "MID") == 0) {  /* 求出判断式，非零才执行分支。 */
        bluetooth_send_str("MID=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(mid_mask);  /* 按十进制写入非负整数。 */
        bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }

    if (cmd[0] == 'K' && cmd[1] == 'P' && cmd[2] == '=') {  /* 所列条件同时成立时。 */
        value = parse_int(cmd + 3, &ok);  /* 把命令中的数字字符转为整数，写入数值。 */
        if (ok) { g_car.pid.kp_q8 = (int16_t)value; g_car.pid.i_sum = 0; }  /* ok非零时，计算并保存比例系数Q8，清零或复位累计偏差。 */
    } else if (cmd[0] == 'K' && cmd[1] == 'I' && cmd[2] == '=') {  /* 前面分支未命中，所列条件同时成立时。 */
        value = parse_int(cmd + 3, &ok);  /* 把命令中的数字字符转为整数，写入数值。 */
        if (ok) { g_car.pid.ki_q8 = (int16_t)value; g_car.pid.i_sum = 0; }  /* ok非零时，计算并保存积分系数Q8，清零或复位累计偏差。 */
    } else if (cmd[0] == 'K' && cmd[1] == 'D' && cmd[2] == '=') {  /* 前面分支未命中，所列条件同时成立时。 */
        value = parse_int(cmd + 3, &ok);  /* 把命令中的数字字符转为整数，写入数值。 */
        if (ok) { g_car.pid.kd_q8 = (int16_t)value; g_car.pid.output_last = 0; }  /* ok非零时，计算并保存微分系数Q8，清零或复位上一拍滤波输出。 */
    } else if (cmd[0] == 'G' && cmd[1] == 'E' && cmd[2] == 'T' && cmd[3] == '\0') {  /* 前面分支未命中，所列条件同时成立时。 */
        bluetooth_report();  /* 处理调试串口 bluetooth_report。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    } else if (cmd[0] == 'R' && cmd[1] == 'E' && cmd[2] == 'S' && cmd[3] == 'E' &&
               cmd[4] == 'T' && cmd[5] == '\0') {  /* 前面分支未命中，所列条件同时成立时。 */
        pid_init(&g_car.pid);  /* 装入Q8增益并复位控制器。 */
        bluetooth_report();  /* 处理调试串口 bluetooth_report。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    } else {  /* 前面分支未命中。 */
        bluetooth_send_str("ERR\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
        return;  /* 结束本次调用，控制权交还调用者。 */
    }

    if (ok) bluetooth_report();  /* ok非零时，处理调试串口 bluetooth_report。 */
    else    bluetooth_send_str("ERR\r\n");  /* 前面分支未命中，追加串口文字，遇换行才提交整帧。 */
}

void bluetooth_init(void)  /* 接口用途：配置USB转串口的USART3。 */
{
    GPIO_InitTypeDef  g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    USART_InitTypeDef usart;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */

    /* STM32 TX 接 HC-05 RX；STM32 RX 接 HC-05 TX；两者必须共地。 */
    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Pin = BT_TX_PIN; g.GPIO_Mode = GPIO_Mode_AF_PP;  /* 设置待配置引脚，取值为BT_TX_PIN，设置引脚输入输出模式，取值为GPIO_Mode_AF_PP。 */
    g.GPIO_Speed = GPIO_Speed_50MHz;  /* 设置输出驱动速率，取值为GPIO_Speed_50MHz。 */
    GPIO_Init(BT_PORT, &g);  /* 应用引脚配置。 */
    g.GPIO_Pin = BT_RX_PIN; g.GPIO_Mode = GPIO_Mode_IN_FLOATING;  /* 设置待配置引脚，取值为BT_RX_PIN，设置引脚输入输出模式，取值为GPIO_Mode_IN_FLOATING。 */
    GPIO_Init(BT_PORT, &g);  /* 应用引脚配置。 */

    USART_StructInit(&usart);  /* 配置串口 USART_StructInit。 */
    usart.USART_BaudRate = BT_BAUD;  /* 设置串口波特率，取值为BT_BAUD。 */
    usart.USART_WordLength = USART_WordLength_8b;  /* 设置usart.USART_WordLength，取值为USART_WordLength_8b。 */
    usart.USART_StopBits = USART_StopBits_1;  /* 设置usart.USART_StopBits，取值为USART_StopBits_1。 */
    usart.USART_Parity = USART_Parity_No;  /* 设置usart.USART_Parity，取值为USART_Parity_No。 */
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;  /* 设置usart.USART_HardwareFlowControl，取值为USART_HardwareFlowControl_None。 */
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;  /* 计算并保存usart.USART_Mode。 */
    USART_Init(BT_USART, &usart);  /* 应用波特率和串口帧格式。 */
    USART_Cmd(BT_USART, ENABLE);  /* 配置串口 USART_Cmd。 */
    NVIC_SetPriority(USART3_IRQn, 5u);  /* 配置中断 NVIC_SetPriority。 */
    NVIC_EnableIRQ(USART3_IRQn);  /* 允许处理该中断。 */
    USART_ITConfig(BT_USART, USART_IT_RXNE, ENABLE);  /* 配置串口中断源。 */
}

/* 主循环写一行，USART3 的 TXE 中断每次取一个字节。
 * 索引为 uint8_t，255 加一自然回到 0。空一格区分队列满与空。
 * pending 是正在拼接的一行，published 之前才允许中断读取。
 * 堵塞时放弃整行，不向 VOFA+ 输出缺字段的半帧。 */
static uint8_t tx_bytes[256];  /* 跨调用保留tx_bytes[256]。 */
static volatile uint8_t tx_read, tx_published;  /* 跨调用保留发送队列读位置、已提交的发送边界。 */
static uint8_t tx_pending, tx_overflow;  /* 跨调用保留待提交的发送位置、tx_overflow。 */

static void tx_ready(void)  /* 接口用途：取出一个字节发给上位机。 */
{
    if (tx_read != tx_published) {  /* 发送队列读位置不等于已提交的发送边界时。 */
        USART_SendData(BT_USART, tx_bytes[tx_read]);  /* 将待发字节写入串口数据寄存器。 */
        tx_read++;  /* 发送队列读位置加一。 */
    }
    if (tx_read == tx_published) USART_ITConfig(BT_USART, USART_IT_TXE, DISABLE);  /* 发送队列读位置等于已提交的发送边界时，配置串口中断源。 */
}

void bluetooth_send_str(const char *s)  /* 接口用途：追加串口文字，遇换行才提交整帧。 */
{
    while (*s) {  /* 条件为真就重复，条件失效后退出循环。 */
        uint8_t c = (uint8_t)*s++;  /* 计算并保存c。 */
        uint8_t next = (uint8_t)(tx_pending + 1u);  /* 计算并保存下一索引或候选值。 */
        if (next == tx_read) tx_overflow = 1;  /* 下一索引或候选值等于发送队列读位置时，将tx_overflow置为1。 */
        if (!tx_overflow) {  /* tx_overflow为零时。 */
            tx_bytes[tx_pending] = c;  /* 设置tx_bytes[tx_pending]，取值为c。 */
            tx_pending = next;  /* 设置待提交的发送位置，取值为下一索引或候选值。 */
        }
        if (c != '\n') continue;  /* 求出判断式，非零才执行分支，跳过本轮剩余工作。 */
        if (tx_overflow) {  /* tx_overflow非零时。 */
            tx_pending = tx_published;  /* 设置待提交的发送位置，取值为已提交的发送边界。 */
            tx_overflow = 0;  /* 清零或复位tx_overflow。 */
            tx_dropped++;  /* tx_dropped加一。 */
        } else {  /* 前面分支未命中。 */
            __DMB();  /* 保证前面的数据写入先于索引发布。 */
            tx_published = tx_pending;  /* 设置已提交的发送边界，取值为待提交的发送位置。 */
            USART_ITConfig(BT_USART, USART_IT_TXE, ENABLE);  /* 配置串口中断源。 */
        }
    }
}

/* 仅供已停轮的独立阶跃试验导出长 CSV，行驶中的遥测禁止等待。 */
uint8_t bluetooth_tx_empty(void)  /* 接口用途：处理调试串口 bluetooth_tx_empty。 */
{
    return tx_read == tx_published;  /* 读指针追上已提交的位置表示暂无待发数据。 */
}

void bluetooth_send_num(uint32_t n)  /* 接口用途：按十进制写入非负整数。 */
{
    char buf[11];  /* 声明buf[11]。 */
    char *p = buf + 10;  /* 计算并保存p。 */
    *p = '\0';  /* 计算并保存p。 */
    if (n == 0) *--p = '0';  /* n等于0时，减一。 */
    else while (n && p > buf) { *--p = (char)('0' + (n % 10)); n /= 10; }  /* 前面分支未命中，条件为真就重复，条件失效后退出循环。 */
    bluetooth_send_str(p);  /* 追加串口文字，遇换行才提交整帧。 */
}

/* 发送有符号十进制整数，适合 FireWater 的负误差和负转向量。 */
static void bluetooth_send_signed(int32_t value)  /* 接口用途：处理调试串口 bluetooth_send_signed。 */
{
    if (value < 0) bluetooth_send_str("-");  /* 数值小于0时，追加串口文字，遇换行才提交整帧。 */
    bluetooth_send_num(value < 0 ? 0u - (uint32_t)value : (uint32_t)value);  /* 按十进制写入非负整数。 */
}

/*
 * FireWater 数据帧：
 *   error,steer,base,left_cmd,right_cmd\r\n
 * 每个字段都是一个通道，VOFA+ 选择 FireWater 后可直接绘图。
 * 主循环每 20 ms 提交一次，发送由中断完成。
 */
void bluetooth_send_firewater(int32_t error, int32_t steer,
                              int32_t base, int32_t left_cmd,
                              int32_t right_cmd)  /* 接口用途：向上位机提交五列数据。 */
{
    bluetooth_send_signed(error);     bluetooth_send_str(",");  /* 处理调试串口 bluetooth_send_signed。 */
    bluetooth_send_signed(steer);     bluetooth_send_str(",");  /* 处理调试串口 bluetooth_send_signed。 */
    bluetooth_send_signed(base);      bluetooth_send_str(",");  /* 处理调试串口 bluetooth_send_signed。 */
    bluetooth_send_signed(left_cmd);  bluetooth_send_str(",");  /* 处理调试串口 bluetooth_send_signed。 */
    bluetooth_send_signed(right_cmd); bluetooth_send_str("\r\n");  /* 处理调试串口 bluetooth_send_signed。 */
}

void USART3_IRQHandler(void)  /* 接口用途：响应USART3硬件中断。 */
{
    uint32_t status = BT_USART->SR;  /* 设置status，取值为状态寄存器。 */
    if ((status & USART_SR_TXE) && (BT_USART->CR1 & USART_CR1_TXEIE)) tx_ready();  /* 所列条件同时成立时，取出一个字节发给上位机。 */
    if (status & (USART_SR_RXNE | USART_SR_ORE)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
        char c = (char)BT_USART->DR; /* 先读SR再读DR，清除溢出状态 */
        if (status & (USART_SR_ORE | USART_SR_NE | USART_SR_FE)) s_bad_line = 1;  /* 按位检查指定信号，依据结果决定是否执行，将s_bad_line置为1。 */
        if (c == '\r' || c == '\n') {  /* 任一条件成立时。 */
            uint8_t next = (uint8_t)((s_write + 1u) % 8u);  /* 取余，使索引或计数按周期回绕，写入下一索引或候选值。 */
            if (s_cmd_len && !s_bad_line && next != s_read) {  /* 所列条件同时成立时。 */
                s_lines[s_write][s_cmd_len] = '\0';  /* 计算并保存s_lines[s_write][s_cmd_len]。 */
                __DMB();  /* 保证前面的数据写入先于索引发布。 */
                s_write = next;  /* 设置写位置，取值为下一索引或候选值。 */
            }
            s_cmd_len = 0;  /* 清零或复位s_cmd_len。 */
            s_bad_line = 0;  /* 清零或复位s_bad_line。 */
        } else if (s_cmd_len < sizeof(s_lines[0]) - 1u) {  /* 前面分支未命中，求出判断式，非零才执行分支。 */
            s_lines[s_write][s_cmd_len++] = c;  /* s_lines[s_write][s_cmd_len加一。 */
        } else {  /* 前面分支未命中。 */
            s_bad_line = 1;  /* 将s_bad_line置为1。 */
        }
    }
}

void bluetooth_poll(void)  /* 接口用途：处理上位机命令与扫描结果。 */
{
    /* 每次最多处理一条，给10ms控制循环留出运行时间。 */
    if (s_read != s_write) {  /* 读位置不等于写位置时。 */
        __DMB();  /* 保证前面的数据写入先于索引发布。 */
        bluetooth_command(s_lines[s_read]);  /* 处理调试串口 bluetooth_command。 */
        s_read = (uint8_t)((s_read + 1u) % 8u);  /* 取余，使索引或计数按周期回绕，写入读位置。 */
    }
    /* 云台扫描完成一次，主动上报最近距离及角度。 */
    if (servo_scan_take_done()) {  /* 求出判断式，非零才执行分支。 */
        bluetooth_send_str("SCAN MIN=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(servo_scan_min_cm());  /* 按十进制写入非负整数。 */
        bluetooth_send_str(" AT=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(servo_scan_min_deg());  /* 按十进制写入非负整数。 */
        bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
    }
    /* 行驶中右侧雷达每看一次，上报该方向的距离。 */
    if (servo_radar_take_done()) {  /* 求出判断式，非零才执行分支。 */
        bluetooth_send_str("RADAR MIN=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(servo_radar_min_cm());  /* 按十进制写入非负整数。 */
        bluetooth_send_str(" AT=");  /* 追加串口文字，遇换行才提交整帧。 */
        bluetooth_send_num(servo_radar_min_deg());  /* 按十进制写入非负整数。 */
        bluetooth_send_str("\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
    }
}
