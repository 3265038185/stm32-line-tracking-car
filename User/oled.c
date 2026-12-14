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
#include <string.h>
#include "oled.h"
#include "car_config.h"

/*
 * 【I2C/OLED 基础】SCL 是时钟线，SDA 是数据线；I2C1 重映射到 PB8/PB9；
 * OLED 先收控制字节，再收命令或显示数据；每次发送都必须等待事件完成。
 */

/* ---------- 5x7 字库（LSB=顶行），含显示所需字符 ----------
 * 索引：0~9 数字, 10 ':', 11 '.', 12 ' ', 13 '=', 14 'T', 15 'D',
 *       16 'm', 17 's', 18 '-', 19 'E', 20 'V', 21 'L', 22 'R' */
static const uint8_t FONT5X7[][5] = {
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
};

/* OLED 初始化成功后才允许后续刷新；失败时彻底停用，避免阻塞主循环。 */
static uint8_t s_oled_ready = 0;

static uint8_t font_index(char c)
{
    if (c >= '0' && c <= '9') return (uint8_t)(c - '0');
    switch (c) {
        case ':': return 10;
        case '.': return 11;
        case ' ': return 12;
        case '=': return 13;
        case 'T': return 14;
        case 'D': return 15;
        case 'm': return 16;
        case 's': return 17;
        case '-': return 18;
        case 'E': return 19;
        case 'V': return 20;
        case 'L': return 21;
        case 'R': return 22;
        case 'S': return 23;
        case 'O': return 24;
        case 'P': return 25;
        case 'U': return 26;
        case 'N': return 27;
        case 'I': return 28;
        case 'M': return 29;
        case 'W': return 30;
        case 'A': return 31;
        case 'B': return 32;
        case 'C': return 33;
        case 'G': return 34;
        case 'H': return 35;
        case 'J': return 36;
        case 'K': return 37;
        case 'c': return 38;
        case 'r': return 39;
        case 'o': return 40;
        case 'i': return 41;
        case 'n': return 42;
        case 'g': return 43;
        default:  return 12;   /* 未知字符按空格 */
    }
}

/* ---------- I2C 底层（软件等待事件） ---------- */
static uint8_t i2c_wait_event(uint32_t event)
{
    /* OLED 未接、地址错误或总线被拉死时，超时退出而不是永久卡死。 */
    /* 400 kHz 下一个字节约 23 us。异常应答不能让控制任务等上百万轮。 */
    uint32_t timeout = 2048u;
    while (!I2C_CheckEvent(OLED_I2C, event)) {
        if (--timeout == 0u) return 0u;
    }
    return 1u;
}

/* ctrl 决定接下来是配置命令（0x00）还是写屏数据（0x40）；
 * data 指向第一个字节，len 指明要传多少字节。
 * 返回 1 表示发送完成，失败时跳到 fail 统一释放总线。 */
static uint8_t oled_send(uint8_t ctrl, const uint8_t *data, uint8_t len)
{
    uint8_t i;

    if (!s_oled_ready) return 0u;

    I2C_GenerateSTART(OLED_I2C, ENABLE);
    if (!i2c_wait_event(I2C_EVENT_MASTER_MODE_SELECT)) goto fail;
    /* SPL 接口发送的是已左移的 8 位地址：7 位 0x3C -> 0x78。 */
    I2C_Send7bitAddress(OLED_I2C, OLED_I2C_ADDR, I2C_Direction_Transmitter);
    if (!i2c_wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED)) goto fail;

    I2C_SendData(OLED_I2C, ctrl);
    if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) goto fail;
    for (i = 0; i < len; i++) {
        I2C_SendData(OLED_I2C, data[i]);
        if (!i2c_wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED)) goto fail;
    }
    I2C_GenerateSTOP(OLED_I2C, ENABLE);
    return 1u;

fail:
    I2C_GenerateSTOP(OLED_I2C, ENABLE);
    s_oled_ready = 0u;
    return 0u;
}

/* 只保存四行字符，实际发出的内容和待显示内容分开保存。
 * 控制任务只改内存。空闲时每次最多写两个字符，不在行驶中清整屏。 */
enum { TEXT_ROWS = 4, TEXT_COLS = 21, CHUNK_CHARS = 2 };
static char desired[TEXT_ROWS][TEXT_COLS], visible[TEXT_ROWS][TEXT_COLS];

static uint8_t write_page(uint8_t page, uint8_t col, const uint8_t *data, uint8_t count)
{
    uint8_t pos[3];
    pos[0] = (uint8_t)(0xB0 | page);
    pos[1] = col & 15u;
    pos[2] = (uint8_t)(0x10 | (col >> 4));
    return oled_send(0x00, pos, sizeof(pos)) && oled_send(0x40, data, count);
}

static void set_line(uint8_t page, const char *s)
{
    uint8_t i = 0;
    while (i < TEXT_COLS && *s) desired[page][i++] = *s++;
    memset(desired[page]+i, ' ', TEXT_COLS-i);
}

void oled_service(void)
{
    uint8_t row, col, n, i;
    uint8_t pixels[6 * CHUNK_CHARS];
    if (!s_oled_ready) return;
    for (row = 0; row < TEXT_ROWS; row++) {
        for (col = 0; col < TEXT_COLS; col++) {
            if (desired[row][col] == visible[row][col]) continue;
            n = col + CHUNK_CHARS <= TEXT_COLS ? CHUNK_CHARS : TEXT_COLS - col;
            for (i = 0; i < n; i++) {
                memcpy(pixels+6*i, FONT5X7[font_index(desired[row][col+i])], 5);
                pixels[6*i+5] = 0;
            }
            if (write_page(row, col*6, pixels, n*6))
                memcpy(visible[row]+col, desired[row]+col, n);
            return;
        }
    }
}

/* 无符号数字转字符串（追加到 dst 后，返回结尾指针） */
static char *append_num(char *dst, uint32_t n)
{
    char tmp[11];
    uint8_t i = 0;
    if (n == 0) tmp[i++] = '0';
    while (n) { tmp[i++] = (char)('0' + (n % 10)); n /= 10; }
    while (i > 0) *dst++ = tmp[--i];
    return dst;
}

/* 有符号数字转字符串 */
static char *append_signed(char *dst, int32_t n)
{
    if (n < 0) { *dst++ = '-'; return append_num(dst, 0u - (uint32_t)n); }
    return append_num(dst, (uint32_t)n);
}

/* ---------- 对外接口 ---------- */
void oled_init(void)
{
    GPIO_InitTypeDef  g;
    I2C_InitTypeDef   i2c;
    static const uint8_t init_cmds[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xFF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_StructInit(&g);
    g.GPIO_Pin   = OLED_SCL_PIN | OLED_SDA_PIN;
    g.GPIO_Mode  = GPIO_Mode_AF_OD;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(OLED_PORT, &g);

    I2C_StructInit(&i2c);
    /* I2C1 位于 APB1。36 MHz、快速模式 Duty=2 时 CCR 分频值为30；PB8/PB9 为开漏，释放到高电平依赖上拉。 */
    i2c.I2C_ClockSpeed = 400000;
    i2c.I2C_Mode       = I2C_Mode_I2C;
    i2c.I2C_DutyCycle  = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1 = 0x00;
    i2c.I2C_Ack        = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(OLED_I2C, &i2c);
    I2C_Cmd(OLED_I2C, ENABLE);

    /* 先允许发送初始化帧；若设备无应答，oled_send() 会自动停用 OLED。 */
    s_oled_ready = 1u;
    if (!oled_send(0x00, init_cmds, sizeof(init_cmds))) return;
    /* 物理清屏仅执行一次，启动控制节拍前完成。 */
    {
        static const uint8_t zero[128] = {0};
        uint8_t page;
        for (page = 0; page < 8; page++)
            if (!write_page(page, 0, zero, sizeof(zero))) return;
    }
    oled_clear();
    memset(visible, ' ', sizeof(visible));
}

void oled_clear(void)
{
    memset(desired, ' ', sizeof(desired));
}

void oled_show_status(const char *line1, const char *line2)
{
    if (!s_oled_ready) return;
    oled_clear();
    set_line(0, line1);
    set_line(1, line2);       /* 第二行：第 1 页，兼容 128x32/128x64 */
}

void oled_show_avoid_fault(const char *reason, uint32_t stage,
    uint32_t queries, uint32_t frames, uint32_t bytes, uint32_t errors,
    int16_t left, int16_t right)
{
    char line[22], *p;
    if (!s_oled_ready) return;
    oled_clear();
    p = line; *p++ = 'V'; *p++ = '3'; *p++ = ' '; *p++ = 'S';
    p = append_num(p, stage > 99u ? 99u : stage); *p++ = ' ';
    while (*reason && p < line + 21) *p++ = *reason++;
    *p = 0; set_line(0, line);
    p = line; *p++ = 'Q'; p = append_num(p, queries > 9999u ? 9999u : queries);
    *p++ = ' '; *p++ = 'F'; p = append_num(p, frames > 9999u ? 9999u : frames);
    *p = 0; set_line(1, line);
    p = line; *p++ = 'B'; p = append_num(p, bytes > 9999u ? 9999u : bytes);
    *p++ = ' '; *p++ = 'E'; p = append_num(p, errors > 9999u ? 9999u : errors);
    *p = 0; set_line(2, line);
    p = line; *p++ = 'L'; p = append_signed(p, left);
    *p++ = ' '; *p++ = 'R'; p = append_signed(p, right);
    *p = 0; set_line(3, line);
}

/* 调参显示：第 1 行误差，第 2 行左右轮目标速度 */
void oled_show_ring(const char *label)
{
    if (s_oled_ready) set_line(2, label);
}

void oled_show_tuning(int16_t error, int16_t speed_l, int16_t speed_r)
{
    char l1[10], l2[19], *p;

    if (!s_oled_ready) return;
    p = l1; *p++ = 'E'; *p++ = '='; p = append_signed(p, error);
    *p = '\0';
    p = l2; *p++ = 'L'; *p++ = '='; p = append_signed(p, speed_l);
    *p++ = ' '; *p++ = 'R'; *p++ = '='; p = append_signed(p, speed_r);
    *p = '\0';
    set_line(0, l1);
    set_line(1, l2);          /* 第二行：第 1 页 */
}

/* 绕障右看诊断：侧向距离、当前避障阶段和舵机目标角。
 * A 是固件发出的目标角，不是舵机反馈；A 在变而舵机轴不动，问题在舵机、
 * 供电或 PA6 接线，不在避障状态机。 */
void oled_show_side(int16_t cm, uint8_t stage, uint8_t angle)
{
    char line[22], *p;
    if (!s_oled_ready) return;
    /* 不清屏：补空格覆盖，避免 1KB I2C 传输拖慢 AT8236 帧解析。 */
    p = line; *p++ = 'S'; *p++ = 'I'; *p++ = 'D'; *p++ = 'E'; *p++ = '=';
    p = append_signed(p, cm);
    *p = '\0'; set_line(0, line);
    p = line; *p++ = 'S'; *p++ = 'T'; *p++ = '='; p = append_num(p, stage);
    *p++ = ' '; *p++ = 'A'; *p++ = '='; p = append_num(p, angle);
    *p = '\0'; set_line(1, line);
}

void oled_show_distance(uint16_t cm, uint8_t stage, int16_t error, uint8_t mask,
                        uint8_t flags, uint8_t centered, uint8_t raw,
                        uint8_t at_front, uint8_t servo_angle)
{
    char line[22], *p;
    if (!s_oled_ready) return;
    /* 不清屏：补空格覆盖，减少 I2C 阻塞。 */
    p = line; *p++ = 'C'; *p++ = 'M'; *p++ = '='; p = append_num(p, cm);
    *p = '\0'; set_line(0, line);
    p = line; *p++ = 'S'; *p++ = 'T'; *p++ = '='; p = append_num(p, stage);
    *p++ = ' '; *p++ = 'E'; *p++ = '='; p = append_signed(p, error);
    *p = '\0'; set_line(1, line);
    p = line; *p++ = 'M'; *p++ = '='; p = append_num(p, mask);
    *p++ = ' '; *p++ = 'A'; *p++ = '='; p = append_num(p, at_front);
    *p++ = ' '; *p++ = 'S'; *p++ = '='; p = append_num(p, servo_angle);
    *p = '\0'; set_line(2, line);
    p = line; *p++ = 'F'; *p++ = '='; p = append_num(p, flags);
    *p++ = ' '; *p++ = 'C'; *p++ = '='; p = append_num(p, centered);
    *p++ = ' '; *p++ = 'R'; *p++ = '='; p = append_num(p, raw);
    *p = '\0'; set_line(3, line);
}

/* 每行一个完整32位原值，兼容32像素高屏幕。 */
void oled_show_encoder_jump(uint32_t l0, uint32_t l1, uint32_t r0, uint32_t r1)
{
    uint32_t values[4]; uint8_t i; char line[18], *p;
    values[0]=l0; values[1]=l1; values[2]=r0; values[3]=r1;
    if (!s_oled_ready) return;
    oled_clear();
    for (i=0; i<4; ++i) {
        p=line; *p++=i<2?'L':'R'; *p++=(i&1)?'1':'0'; *p++='=';
        p=append_signed(p,(int32_t)values[i]); *p=0;
        set_line(i, line);
    }
}
