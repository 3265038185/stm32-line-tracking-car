/**
 ******************************************************************************
 * @file    oled.c
 * @brief   SSD1306 0.96" OLED (128x64) 驱动，I2C1（重映射 PB8/PB9）。
 *           - I2C 主发送（软件等待 ACK）
 *           - SSD1306 初始化 + 清屏 + 5x7 字库字符串/数字显示
 *           - 调参显示（误差、左右轮目标速度）
 *           SPL 实现。
 *           ACK 是屏幕的应答。等待有次数上限，超时后结束本次传输。
 ******************************************************************************
 */
/* 初学者导读
 * 显示是控制状态的观察窗口。遇到停车先记录完整阶段和原因，例如 S7 NO ENC；屏上同为 STOP，可能分别来自终点、循迹急转或避障。查调用者比在字模表里搜索原因更有效。
 */
#include <string.h>  /* 引入string.h中的接口与类型。 */
#include "odometry.h" /* ODOM_TRIP_UNKNOWN 说明本次不能可靠计算总路程。 */
#include "oled.h"  /* 引入oled.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

/*
 * 【I2C/OLED 基础】SCL 是时钟线，SDA 是数据线；I2C1 重映射到 PB8/PB9；
 * OLED 先收控制字节，再收命令或显示数据；每次发送都必须等待事件完成。
 */

/* ---------- 5x7 字库（LSB=顶行），含显示所需字符 ----------
 * 索引：0~9 数字, 10 ':', 11 '.', 12 ' ', 13 '=', 14 'T', 15 'D',
 *       16 'm', 17 's', 18 '-', 19 'E', 20 'V', 21 'L', 22 'R' */
static const uint8_t FONT5X7[][5] = {  /* 计算并保存FONT5X7[][5]。 */
    {0x3E,0x51,0x49,0x45,0x3E},  /* '0' */
    {0x00,0x42,0x7F,0x40,0x00},  /* '1' */
    {0x42,0x61,0x51,0x49,0x46},  /* '2' */
    {0x21,0x41,0x45,0x4B,0x31},  /* '3' */
    {0x18,0x14,0x12,0x7F,0x10},  /* '4' */
    {0x27,0x45,0x45,0x45,0x39},  /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30},  /* '6' */
    {0x01,0x71,0x09,0x05,0x03},  /* '7' */
    {0x36,0x49,0x49,0x49,0x36},  /* '8' */
    {0x06,0x49,0x49,0x29,0x1E},  /* '9' */
    {0x00,0x36,0x36,0x00,0x00},  /* ':' */
    {0x00,0x60,0x60,0x00,0x00},  /* '.' */
    {0x00,0x00,0x00,0x00,0x00},  /* ' ' */
    {0x14,0x14,0x14,0x14,0x14},  /* '=' */
    {0x01,0x01,0x7F,0x01,0x01},  /* 'T' */
    {0x7F,0x41,0x41,0x22,0x1C},  /* 'D' */
    {0x7C,0x04,0x78,0x04,0x78},  /* 'm' */
    {0x44,0x4A,0x4A,0x4A,0x31},  /* 's' */
    {0x08,0x08,0x08,0x08,0x08},  /* '-' */
    {0x7F,0x49,0x49,0x49,0x41},  /* 'E' */
    {0x07,0x18,0x60,0x18,0x07},  /* 'V' */
    {0x7F,0x40,0x40,0x40,0x40},  /* 'L' */
    {0x7F,0x09,0x19,0x29,0x46},  /* 'R' */
    {0x46,0x49,0x49,0x49,0x31},  /* S */
    {0x3E,0x41,0x41,0x41,0x3E},  /* O */
    {0x7F,0x09,0x09,0x09,0x06},  /* P */
    {0x3F,0x40,0x40,0x40,0x3F},  /* U */
    {0x7F,0x02,0x04,0x08,0x7F},  /* N */
    {0,0x41,0x7F,0x41,0},       /* I */
    {0x7F,0x02,0x0C,0x02,0x7F},  /* M */
    {0x3F,0x40,0x38,0x40,0x3F},  /* W */
    {0x7E,0x09,0x09,0x09,0x7E},  /* A */
    {0x7F,0x49,0x49,0x49,0x36},  /* B */
    {0x3E,0x41,0x41,0x41,0x22},  /* C */
    {0x3E,0x41,0x49,0x49,0x7A},  /* G */
    {0x7F,0x08,0x08,0x08,0x7F},  /* H */
    {0x20,0x40,0x41,0x3F,0x01},  /* J */
    {0x7F,0x08,0x14,0x22,0x41},  /* K */
    {0x38,0x44,0x44,0x44,0x20}, /* c */
    {0x7c,0x08,0x04,0x04,0x08}, /* r */
    {0x38,0x44,0x44,0x44,0x38}, /* o */
    {0x00,0x44,0x7d,0x40,0x00}, /* i */
    {0x7c,0x08,0x04,0x04,0x78}, /* n */
    {0x0c,0x52,0x52,0x52,0x3e}, /* g */
    {0x3E,0x41,0x51,0x21,0x5E}, /* Q 查询次数 */
    {0x7F,0x09,0x09,0x09,0x01}, /* F 有效累计帧 */
    {0x63,0x14,0x08,0x14,0x63}, /* X */
    {0x07,0x08,0x70,0x08,0x07}, /* Y */
};

/* OLED 初始化成功后才允许后续刷新；失败时彻底停用，避免阻塞主循环。 */
static uint8_t s_oled_ready = 0;  /* 初始化成功之前，禁止向未就绪的屏幕写入。 */

static uint8_t font_index(char c)  /* 接口用途：把待显示字符映射到字模表下标。 */
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');  /* 所列条件同时成立时，按接口类型返回(c - '0')。 */
    switch (c) {  /* 按当前值分派到对应的 case 分支。 */
        case ':': return 10;  /* 冒号使用字模表的第10号图案。 */
        case '.': return 11;  /* 处理'.'，返回11。 */
        case ' ': return 12;  /* 处理' '，返回12。 */
        case '=': return 13;  /* 处理'='，返回13。 */
        case 'T': return 14;  /* 处理'T'，返回14。 */
        case 'D': return 15;  /* 处理'D'，返回15。 */
        case 'm': return 16;  /* 处理'm'，返回16。 */
        case 's': return 17;  /* 处理's'，返回17。 */
        case '-': return 18;  /* 处理'-'，返回18。 */
        case 'E': return 19;  /* 处理'E'，返回19。 */
        case 'V': return 20;  /* 处理'V'，返回20。 */
        case 'L': return 21;  /* 处理'L'，返回21。 */
        case 'R': return 22;  /* 处理'R'，返回22。 */
        case 'S': return 23;  /* 处理'S'，返回23。 */
        case 'O': return 24;  /* 处理'O'，返回24。 */
        case 'P': return 25;  /* 处理'P'，返回25。 */
        case 'U': return 26;  /* 处理'U'，返回26。 */
        case 'N': return 27;  /* 处理'N'，返回27。 */
        case 'I': return 28;  /* 处理'I'，返回28。 */
        case 'M': return 29;  /* 处理'M'，返回29。 */
        case 'W': return 30;  /* 处理'W'，返回30。 */
        case 'A': return 31;  /* 处理'A'，返回31。 */
        case 'B': return 32;  /* 处理'B'，返回32。 */
        case 'C': return 33;  /* 处理'C'，返回33。 */
        case 'G': return 34;  /* 处理'G'，返回34。 */
        case 'H': return 35;  /* 处理'H'，返回35。 */
        case 'J': return 36;  /* 处理'J'，返回36。 */
        case 'K': return 37;  /* 处理'K'，返回37。 */
        case 'c': return 38;  /* 处理'c'，返回38。 */
        case 'r': return 39;  /* 处理'r'，返回39。 */
        case 'o': return 40;  /* 处理'o'，返回40。 */
        case 'i': return 41;  /* 处理'i'，返回41。 */
        case 'n': return 42;  /* 处理'n'，返回42。 */
        case 'g': return 43;  /* 处理'g'，返回43。 */
        case 'Q': return 44;
        case 'F': return 45;
        case 'X': return 46;
        case 'Y': return 47;
        default:  return 12;   /* 未知字符按空格 */
    }
}

/* ---------- I2C 底层（软件等待事件） ---------- */
static uint8_t i2c_wait_event(uint32_t event)  /* 接口用途：限时等待总线事件完成。 */
{
    /* OLED 未接、地址错误或总线被拉死时，超时退出而不是永久卡死。 */
    /* 400 kHz 下一个字节约 23 us。异常应答不能让控制任务等上百万轮。 */
    uint32_t timeout = 2048u;  /* 设置timeout，取值为2048u。 */
    while (!I2C_CheckEvent(OLED_I2C, event)) {  /* 条件为真就重复，条件失效后退出循环。 */
        if (--timeout == 0u) return 0u;  /* 求出判断式，非零才执行分支，返回0u。 */
    }
    return 1u;  /* 返回1u。 */
}

/* ctrl 决定接下来是配置命令（0x00）还是写屏数据（0x40）；
 * data 指向第一个字节，len 指明要传多少字节。
 * 返回 1 表示发送完成，失败时跳到 fail 统一释放总线。 */
static uint8_t oled_send(uint8_t ctrl, const uint8_t *data, uint8_t len)  /* 接口用途：更新显示 oled_send。 */
{
    uint8_t i;  /* 声明i。 */

    if (!s_oled_ready) return 0u;  /* s_oled_ready为零时，返回0u。 */

    I2C_GenerateSTART(OLED_I2C, ENABLE);  /* 向总线申请一次传输。 */
    if (!i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) goto fail;  /* 检查括号内判据的反向结果，跳到fail统一执行后续处理。 */
    /* SPL 接口发送的是已左移的 8 位地址：7 位 0x3C -> 0x78。 */
    I2C_Send7bitAddress(OLED_I2C, OLED_I2C_ADDR, I2C_Direction_Transmitter);  /* 处理屏幕总线 I2C_Send7bitAddress。 */
    if (!i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) goto fail;  /* 检查括号内判据的反向结果，跳到fail统一执行后续处理。 */

    I2C_SendData(OLED_I2C, ctrl);  /* 处理屏幕总线 I2C_SendData。 */
    if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) goto fail;  /* 检查括号内判据的反向结果，跳到fail统一执行后续处理。 */
    for (i = 0; i < len; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        I2C_SendData(OLED_I2C, data[i]);  /* 处理屏幕总线 I2C_SendData。 */
        if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) goto fail;  /* 检查括号内判据的反向结果，跳到fail统一执行后续处理。 */
    }
    I2C_GenerateSTOP(OLED_I2C, ENABLE);  /* 结束传输并释放总线。 */
    return 1u;  /* 返回1u。 */

fail:
    I2C_GenerateSTOP(OLED_I2C, ENABLE);  /* 结束传输并释放总线。 */
    s_oled_ready = 0u;  /* 清零或复位s_oled_ready。 */
    return 0u;  /* 返回0u。 */
}

/* 只保存四行字符，实际发出的内容和待显示内容分开保存。
 * 控制任务只改内存。空闲时每次最多写两个字符，不在行驶中清整屏。 */
enum { TEXT_ROWS = 4, TEXT_COLS = 21, CHUNK_CHARS = 2 };  /* 指定编译期使用的常数值。 */
static char desired[TEXT_ROWS][TEXT_COLS], visible[TEXT_ROWS][TEXT_COLS];  /* 跨调用保留desired[TEXT_ROWS][TEXT_COLS]、visible[TEXT_ROWS][TEXT_COLS]。 */

static uint8_t write_page(uint8_t page, uint8_t col, const uint8_t *data, uint8_t count)  /* 接口用途：按页地址写入屏幕数据。 */
{
    uint8_t pos[3];  /* 声明pos[3]。 */
    pos[0] = (uint8_t)(0xB0 | page);  /* 计算并保存pos[0]。 */
    pos[1] = col & 15u;  /* 计算并保存pos[1]。 */
    pos[2] = (uint8_t)(0x10 | (col >> 4));  /* 右移折算到输出量级，写入pos[2]。 */
    return oled_send(0x00, pos, sizeof(pos)) && oled_send(0x40, data, count);  /* 先写定位命令，成功后才发像素，均成功才返回真。 */
}

static void set_line(uint8_t page, const char *s)  /* 接口用途：保存新文字并用空格覆盖旧尾部。 */
{
    uint8_t i = 0;  /* 清零或复位i。 */
    while (i < TEXT_COLS && *s) desired[page][i++] = *s++;  /* 条件为真就重复，条件失效后退出循环。 */
    memset(desired[page]+i, ' ', TEXT_COLS-i);  /* 逐字节填充指定内存。 */
}

void oled_service(void)  /* 接口用途：在控制间隙刷新最多两个字符。 */
{
    uint8_t row, col, n, i;  /* 声明行号、列号、n、i。 */
    uint8_t pixels[6 * CHUNK_CHARS];  /* 声明CHUNK_CHARS]。 */
    if (!s_oled_ready) return;  /* s_oled_ready为零时，结束本次调用，控制权交还调用者。 */
    for (row = 0; row < TEXT_ROWS; row++) {  /* 按初值、继续条件和步进依次处理各项。 */
        for (col = 0; col < TEXT_COLS; col++) {  /* 按初值、继续条件和步进依次处理各项。 */
            if (desired[row][col] == visible[row][col]) continue;  /* 求出判断式，非零才执行分支，跳过本轮剩余工作。 */
            n = col + CHUNK_CHARS <= TEXT_COLS ? CHUNK_CHARS : TEXT_COLS - col;  /* 设置n，取值为按条件选择两个候选值之一。 */
            for (i = 0; i < n; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
                memcpy(pixels+6*i, FONT5X7[font_index(desired[row][col+i])], 5);  /* 按字节复制数据。 */
                pixels[6*i+5] = 0;  /* 清零或复位pixels[6*i+5]。 */
            }
            if (write_page(row, col*6, pixels, n*6))  /* 求出判断式，非零才执行分支。 */
                memcpy(visible[row]+col, desired[row]+col, n);  /* 按字节复制数据。 */
            return;  /* 结束本次调用，控制权交还调用者。 */
        }
    }
}

/* 无符号数字转字符串（追加到 dst 后，返回结尾指针） */
static char *append_num(char *dst, uint32_t n)  /* 接口用途：将十进制数追加到显示文本。 */
{
    char tmp[11];  /* 声明tmp[11]。 */
    uint8_t i = 0;  /* 清零或复位i。 */
    if (n == 0) tmp[i++] = '0';  /* n等于0时，tmp[i加一。 */
    while (n) { tmp[i++] = (char)('0' + (n % 10)); n /= 10; }  /* 条件为真就重复，条件失效后退出循环。 */
    while (i > 0) *dst++ = tmp[--i];  /* 条件为真就重复，条件失效后退出循环。 */
    return dst;  /* 返回dst。 */
}

/* 有符号数字转字符串 */
static char *append_signed(char *dst, int32_t n)  /* 接口用途：为负数补上符号再追加数值。 */
{
    if (n < 0) { *dst++ = '-'; return append_num(dst, 0u - (uint32_t)n); }  /* n小于0时，dst加一，返回将十进制数追加到显示文本。 */
    return append_num(dst, (uint32_t)n);  /* 返回将十进制数追加到显示文本。 */
}

/* ---------- 对外接口 ---------- */
void oled_init(void)  /* 接口用途：初始化屏幕并执行一次物理清屏。 */
{
    GPIO_InitTypeDef  g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    I2C_InitTypeDef   i2c;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    static const uint8_t init_cmds[] = {  /* 计算并保存init_cmds[]。 */
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xFF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */

    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Pin   = OLED_SCL_PIN | OLED_SDA_PIN;  /* 计算并保存待配置引脚。 */
    g.GPIO_Mode  = GPIO_Mode_AF_OD;  /* 设置引脚输入输出模式，取值为GPIO_Mode_AF_OD。 */
    g.GPIO_Speed = GPIO_Speed_50MHz;  /* 设置输出驱动速率，取值为GPIO_Speed_50MHz。 */
    GPIO_Init(OLED_PORT, &g);  /* 应用引脚配置。 */

    I2C_StructInit(&i2c);  /* 处理屏幕总线 I2C_StructInit。 */
    /* I2C1 位于 APB1。36 MHz、快速模式 Duty=2 时 CCR 分频值为30；PB8/PB9 为开漏，释放到高电平依赖上拉。 */
    i2c.I2C_ClockSpeed = 400000;  /* 设置i2c.I2C_ClockSpeed，取值为400000。 */
    i2c.I2C_Mode       = I2C_Mode_I2C;  /* 设置i2c.I2C_Mode，取值为I2C_Mode_I2C。 */
    i2c.I2C_DutyCycle  = I2C_DutyCycle_2;  /* 设置i2c.I2C_DutyCycle，取值为I2C_DutyCycle_2。 */
    i2c.I2C_OwnAddress1 = 0x00;  /* 设置i2c.I2C_OwnAddress1，取值为0x00。 */
    i2c.I2C_Ack        = I2C_Ack_Enable;  /* 设置i2c.I2C_Ack，取值为I2C_Ack_Enable。 */
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;  /* 设置i2c.I2C_AcknowledgedAddress，取值为I2C_AcknowledgedAddress_7bit。 */
    I2C_Init(OLED_I2C, &i2c);  /* 处理屏幕总线 I2C_Init。 */
    I2C_Cmd(OLED_I2C, ENABLE);  /* 处理屏幕总线 I2C_Cmd。 */

    /* 先允许发送初始化帧；若设备无应答，oled_send() 会自动停用 OLED。 */
    s_oled_ready = 1u;  /* 将s_oled_ready置为1。 */
    if (!oled_send(0x00, init_cmds, sizeof(init_cmds))) return;  /* 检查括号内判据的反向结果，结束本次调用，控制权交还调用者。 */
    /* 物理清屏仅执行一次，启动控制节拍前完成。 */
    {
        static const uint8_t zero[128] = {0};  /* 计算并保存zero[128]。 */
        uint8_t page;  /* 声明页号。 */
        for (page = 0; page < 8; page++)  /* 按初值、继续条件和步进依次处理各项。 */
            if (!write_page(page, 0, zero, sizeof(zero))) return;  /* 检查括号内判据的反向结果，结束本次调用，控制权交还调用者。 */
    }
    oled_clear();  /* 清除待显示的文字。 */
    memset(visible, ' ', sizeof(visible));  /* 逐字节填充指定内存。 */
}

void oled_clear(void)  /* 接口用途：清除待显示的文字。 */
{
    memset(desired, ' ', sizeof(desired));  /* 逐字节填充指定内存。 */
}

void oled_show_status(const char *line1, const char *line2)  /* 接口用途：提交两行状态文字。 */
{
    if (!s_oled_ready) return;  /* s_oled_ready为零时，结束本次调用，控制权交还调用者。 */
    oled_clear();  /* 清除待显示的文字。 */
    set_line(0, line1);  /* 保存新文字并用空格覆盖旧尾部。 */
    set_line(1, line2);       /* 第二行：第 1 页，兼容 128x32/128x64 */
}

/* 发车到停车的时间保留百分之一秒，精度对应10 ms控制拍。
 * TOTAL 表示双轮编码器估算的车身中心总路程，以米为单位。 */
void oled_show_result(uint32_t elapsed_ms, uint32_t distance_mm, uint16_t gain_milli)
{
    char line[22], *p;  /* 屏幕一行有21个字符，末尾再留一个字符串结束符。 */
    if (!s_oled_ready) return;  /* OLED 故障不影响锁定停车。 */
    /* 将停车结果和总路程放在最前两行，四行全部重写，覆盖之前的调试文字。 */
    set_line(0, "STOP END");
    if (distance_mm == ODOM_TRIP_UNKNOWN) {
        set_line(1, "TOTAL=--.---m");  /* 无可信数据时不用零米冒充实测值。 */
    } else {
        memcpy(line, "TOTAL=", 6u);
        p = append_num(line + 6, distance_mm / 1000u);  /* 毫米的整数千位是米数。 */
        *p++ = '.';
        *p++ = (char)('0' + distance_mm / 100u % 10u);
        *p++ = (char)('0' + distance_mm / 10u % 10u);
        *p++ = (char)('0' + distance_mm % 10u);
        *p++ = 'm';
        *p = 0;
        set_line(1, line);            /* 例如 9015 mm 显示 TOTAL=9.015m。 */
    }
    p = line; *p++ = 'T'; *p++ = '=';  /* T 表示本趟总时间。 */
    p = append_num(p, elapsed_ms / 1000u);  /* 整秒数，超过一分钟也直接显示秒。 */
    *p++ = '.';  /* 不使用浮点格式化，避免引入额外库。 */
    *p++ = (char)('0' + elapsed_ms / 100u % 10u);  /* 十分位。 */
    *p++ = (char)('0' + elapsed_ms / 10u % 10u);  /* 百分位。 */
    *p++ = 's'; *p = 0; set_line(2, line);  /* 第三行示例 T=58.07s。 */
    p = line; *p++ = 'G'; *p++ = '=';  /* 保留速度标定值，0 表示本趟未标定。 */
    p = append_num(p, gain_milli);
    *p = 0; set_line(3, line);
}

void oled_show_avoid_fault(const char *reason, uint32_t stage,
    uint32_t queries, uint32_t frames, uint32_t bytes, uint32_t errors,
    int16_t left, int16_t right)  /* 接口用途：更新显示 oled_show_avoid_fault。 */
{
    char line[22], *p;  /* 声明line[22]、p。 */
    if (!s_oled_ready) return;  /* s_oled_ready为零时，结束本次调用，控制权交还调用者。 */
    /* 后面会逐字符移动 reason 指针，先保存判断结果。 */
    uint8_t no_encoder = strcmp(reason, "NO ENC") == 0;
    oled_clear();  /* 清除待显示的文字。 */
    p = line; *p++ = 'V'; *p++ = '3'; *p++ = ' '; *p++ = 'S';  /* 设置p，取值为黑线，p加一，p加一，p加一，p加一。 */
    p = append_num(p, stage > 99u ? 99u : stage); *p++ = ' ';  /* 将十进制数追加到显示文本，写入p，p加一。 */
    while (*reason && p < line + 21) *p++ = *reason++;  /* 条件为真就重复，条件失效后退出循环。 */
    *p = 0; set_line(0, line);  /* 清零或复位p，保存新文字并用空格覆盖旧尾部。 */
    p = line; *p++ = 'Q'; p = append_num(p, queries > 9999u ? 9999u : queries);  /* 设置p，取值为黑线，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'F'; p = append_num(p, frames > 9999u ? 9999u : frames);  /* p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p = 0; set_line(1, line);  /* 清零或复位p，保存新文字并用空格覆盖旧尾部。 */
    p = line; *p++ = 'B'; p = append_num(p, bytes > 9999u ? 9999u : bytes);  /* 设置p，取值为黑线，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'E'; p = append_num(p, errors > 9999u ? 9999u : errors);  /* p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p = 0; set_line(2, line);  /* 清零或复位p，保存新文字并用空格覆盖旧尾部。 */
    /* 缺帧停车时轮令通常已经是零。显示本阶段的通信证据，
     * 不把查询已发出当作对端收到了命令，也不把单个错误断定为断线。 */
    if (no_encoder) {
        set_line(3, !queries ? "NO POLL" : errors ? "UART ERR" :
                    !bytes ? "NO DATA" : !frames ? "NO TOTAL" : "DATA LOST");
        return;
    }
    p = line; *p++ = 'L'; p = append_signed(p, left);  /* 设置p，取值为黑线，p加一，为负数补上符号再追加数值，写入p。 */
    *p++ = ' '; *p++ = 'R'; p = append_signed(p, right);  /* p加一，p加一，为负数补上符号再追加数值，写入p。 */
    *p = 0; set_line(3, line);  /* 清零或复位p，保存新文字并用空格覆盖旧尾部。 */
}

/* 调参显示：第 1 行误差，第 2 行左右轮目标速度 */
void oled_show_ring(const char *label)  /* 接口用途：提交当前路线阶段。 */
{
    if (s_oled_ready) set_line(2, label);  /* s_oled_ready非零时，保存新文字并用空格覆盖旧尾部。 */
}

void oled_show_tuning(int16_t error, int16_t speed_l, int16_t speed_r)  /* 接口用途：更新显示 oled_show_tuning。 */
{
    char l1[10], l2[19], *p;  /* 声明l1[10]、l2[19]、p。 */

    if (!s_oled_ready) return;  /* s_oled_ready为零时，结束本次调用，控制权交还调用者。 */
    p = l1; *p++ = 'E'; *p++ = '='; p = append_signed(p, error);  /* 设置p，取值为l1，p加一，p加一，为负数补上符号再追加数值，写入p。 */
    *p = '\0';  /* 计算并保存p。 */
    p = l2; *p++ = 'L'; *p++ = '='; p = append_signed(p, speed_l);  /* 设置p，取值为l2，p加一，p加一，为负数补上符号再追加数值，写入p。 */
    *p++ = ' '; *p++ = 'R'; *p++ = '='; p = append_signed(p, speed_r);  /* p加一，p加一，p加一，为负数补上符号再追加数值，写入p。 */
    *p = '\0';  /* 计算并保存p。 */
    set_line(0, l1);  /* 保存新文字并用空格覆盖旧尾部。 */
    set_line(1, l2);          /* 第二行：第 1 页 */
}

/* 绕障右看诊断：侧向距离、当前避障阶段和舵机目标角。
 * A 是固件发出的目标角，不是舵机反馈；A 在变而舵机轴不动，问题在舵机、
 * 供电或 PA6 接线，不在避障状态机。 */
void oled_show_side(int16_t cm, uint8_t stage, uint8_t angle)  /* 接口用途：更新显示 oled_show_side。 */
{
    char line[22], *p;  /* 声明line[22]、p。 */
    if (!s_oled_ready) return;  /* s_oled_ready为零时，结束本次调用，控制权交还调用者。 */
    /* 不清屏：补空格覆盖，避免 1KB I2C 传输拖慢 AT8236 帧解析。 */
    p = line; *p++ = 'S'; *p++ = 'I'; *p++ = 'D'; *p++ = 'E'; *p++ = '=';  /* 设置p，取值为黑线，p加一，p加一，p加一，p加一，p加一。 */
    p = append_signed(p, cm);  /* 为负数补上符号再追加数值，写入p。 */
    *p = '\0'; set_line(0, line);  /* 计算并保存p，保存新文字并用空格覆盖旧尾部。 */
    p = line; *p++ = 'S'; *p++ = 'T'; *p++ = '='; p = append_num(p, stage);  /* 设置p，取值为黑线，p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'A'; *p++ = '='; p = append_num(p, angle);  /* p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p = '\0'; set_line(1, line);  /* 计算并保存p，保存新文字并用空格覆盖旧尾部。 */
}

void oled_show_distance(uint16_t cm, uint8_t stage, int16_t error, uint8_t mask,
                        uint8_t flags, uint8_t centered, uint8_t raw,
                        uint8_t at_front, uint8_t servo_angle)  /* 接口用途：更新显示 oled_show_distance。 */
{
    char line[22], *p;  /* 声明line[22]、p。 */
    if (!s_oled_ready) return;  /* s_oled_ready为零时，结束本次调用，控制权交还调用者。 */
    /* 不清屏：补空格覆盖，减少 I2C 阻塞。 */
    p = line; *p++ = 'C'; *p++ = 'M'; *p++ = '='; p = append_num(p, cm);  /* 设置p，取值为黑线，p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p = '\0'; set_line(0, line);  /* 计算并保存p，保存新文字并用空格覆盖旧尾部。 */
    p = line; *p++ = 'S'; *p++ = 'T'; *p++ = '='; p = append_num(p, stage);  /* 设置p，取值为黑线，p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'E'; *p++ = '='; p = append_signed(p, error);  /* p加一，p加一，p加一，为负数补上符号再追加数值，写入p。 */
    *p = '\0'; set_line(1, line);  /* 计算并保存p，保存新文字并用空格覆盖旧尾部。 */
    p = line; *p++ = 'M'; *p++ = '='; p = append_num(p, mask);  /* 设置p，取值为黑线，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'A'; *p++ = '='; p = append_num(p, at_front);  /* p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'S'; *p++ = '='; p = append_num(p, servo_angle);  /* p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p = '\0'; set_line(2, line);  /* 计算并保存p，保存新文字并用空格覆盖旧尾部。 */
    p = line; *p++ = 'F'; *p++ = '='; p = append_num(p, flags);  /* 设置p，取值为黑线，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'C'; *p++ = '='; p = append_num(p, centered);  /* p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p++ = ' '; *p++ = 'R'; *p++ = '='; p = append_num(p, raw);  /* p加一，p加一，p加一，将十进制数追加到显示文本，写入p。 */
    *p = '\0'; set_line(3, line);  /* 计算并保存p，保存新文字并用空格覆盖旧尾部。 */
}

/* 每行一个完整32位原值，兼容32像素高屏幕。 */
void oled_show_encoder_jump(uint32_t l0, uint32_t l1, uint32_t r0, uint32_t r1)  /* 接口用途：更新显示 oled_show_encoder_jump。 */
{
    uint32_t values[4]; uint8_t i; char line[18], *p;  /* 声明values[4]，声明i，声明line[18]、p。 */
    values[0]=l0; values[1]=l1; values[2]=r0; values[3]=r1;  /* 设置values[0]，取值为l0，设置values[1]，取值为l1，设置values[2]，取值为r0，设置values[3]，取值为r1。 */
    if (!s_oled_ready) return;  /* s_oled_ready为零时，结束本次调用，控制权交还调用者。 */
    oled_clear();  /* 清除待显示的文字。 */
    for (i=0; i<4; ++i) {  /* 按初值、继续条件和步进依次处理各项。 */
        p=line; *p++=i<2?'L':'R'; *p++=(i&1)?'1':'0'; *p++='=';  /* 设置p，取值为黑线，p加一，p加一，p加一。 */
        p=append_signed(p,(int32_t)values[i]); *p=0;  /* 为负数补上符号再追加数值，写入p，清零或复位p。 */
        set_line(i, line);  /* 保存新文字并用空格覆盖旧尾部。 */
    }
}
