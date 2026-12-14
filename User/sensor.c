/**
 ******************************************************************************
 * @file    sensor.c
 * @brief   5 路 TCRT5000 数字量循迹传感器读取与加权误差计算
 *
 * 原理：TCRT5000 输出经过 LM393 比较器整形，是数字量 0/1。5 路横向
 *   等间距排列（PA0~PA4），压到黑线的那一路输出有效电平（SENSOR_BLACK_LEVEL）。
 *
 * 位置误差计算：给 5 路从左到右赋权重 [-2,-1,0,+1,+2]，对压线通道
 *   加权求和再除以压线通道数，放大 100 倍 → 连续误差 e∈[-200,+200]。
 *   e<0 车偏左，e>0 车偏右，e=0 居中。多路同时压线时取平均，降低抖动。
 *
 * 异常处理：
 *   - 全白丢线（active==0）：保持上次误差并置丢线标志，由上层降速处理；
 *   - 全黑（active==5）：权重和恒为 0 → 误差=0 居中直行（宽线/十字）。
 *
 * SPL 实现。状态：已编译通过（0 错误），未实测；有效电平待标定。
 ******************************************************************************
 */
/* 初学者导读
 * 五位位图的最低位代表车头左端。读调试数据时先确认是物理采样还是选线后的结果；两个不相邻的黑点可能属于两条支路，直接平均会得到一条并不存在的中央线。全白时必须同时查看 lost。
 */
#include "sensor.h"
#include "car_config.h"

/*
 * 【本文件流程】sensor_init() 配置 PA0~PA4 为输入；
 * 本车实际接线为：PA0←OUT5、PA1←OUT4、PA2←OUT3、PA3←OUT2、PA4←OUT1。
 * sensor_update() 读取五个电平并判断哪些传感器压到黑线；
 * SENSOR_WEIGHT 把左/中/右转换为负/零/正误差；
 * 主程序从 sensor_t.error 读取误差，再计算左右轮速度。
 * GPIO 读到的是电压电平，SENSOR_BLACK_LEVEL 才负责把电平解释为黑线。
 *
 * 【传感器电位器调节流程】
 * 1. 调节时先拔掉所有信号线，只保留传感器 VCC、GND；
 * 2. 传感器使用 5 V 供电；
 * 3. 将传感器正对纯白色背景，距离约 2.5 cm；
 * 4. 螺丝只能顺时针微调，顺时针是灵敏度从近距离逐渐调到远距离；
 * 5. 不要逆时针调节，因为逆时针方向对应最大距离，容易失去调节余量；
 * 6. 调好后按紧螺丝，再断电、接回信号线；
 * 7. 由于模块使用 5 V，OUT 接 STM32 前仍必须经过分压或电平转换。
 */

/* 5 路权重（左→右）：-2,-1,0,+1,+2 */


/* 每路对应的 GPIO 引脚（PA0~PA4） */
static const uint16_t SENSOR_PIN[5] = {
    SENSOR1_PIN, SENSOR2_PIN, SENSOR3_PIN, SENSOR4_PIN, SENSOR5_PIN
};

/* 将连续的有效探头划为一组，选择距上次位置最近的一组。
 * 距离相同时保留旧位置，不用从左到右的扫描次序决定转向。
 * 这是局部连续性推断，不能保证在真实交叉口选择指定路线。 */
static int16_t select_line(uint8_t raw, int16_t previous)
{
    uint8_t i = 0, first, last;
    int16_t candidate, distance, best_distance = 1000, best = previous;
    uint8_t tie = 0;
    while (i < 5u) {
        if (!(raw & (1u << i))) { i++; continue; }
        first = i;
        while (i < 5u && (raw & (1u << i))) i++;
        last = i - 1u;
        /* first 和 last 是这簇黑点的左右端下标。
         * 下标 2 在车头中央。
         * 例如只有下标 1 亮时误差为 -100；
         * 下标 1 和 2 同时亮时取中点 -50。 */
        candidate = (int16_t)(((int16_t)first + last - 4) * SENSOR_ERROR_SCALE / 2);
        distance = candidate - previous;
        if (distance < 0) distance = -distance;
        if (distance < best_distance) {
            best_distance = distance;
            best = candidate;
            tie = 0;
        } else if (distance == best_distance) {
            tie = 1;
        }
    }
    return tie ? previous : best;
}

uint8_t mid_mask, mid_valid;
int16_t mid_error;

static void mid_update(void)
{
    static uint8_t older, previous;
    uint8_t sample = (uint8_t)((GPIO_ReadInputData(GPIOB) >> 12) & 15u);
    uint8_t i, count = 0;
    int16_t sum = 0;
    if (!MID_BLACK_LEVEL) sample ^= 15u;
    /* 对每一位分别表决。
     * 三个读数任意两个都是 1，结果就是 1。
     * 例如同一个探头依次读到 1、0、1，本拍仍判它压到了黑线。 */
    mid_mask = (older & previous) | (previous & sample) | (older & sample);
    older = previous;
    previous = sample;
    for (i = 0; i < 4; ++i) {
        /* 前五路为 -200/-100/0/+100/+200；按安装位置，中排四路
         * 分别落在相邻两前探头之间，暂取中点 -150/-50/+50/+150。 */
        if (mid_mask & (1u << i)) { sum += 100 * (int)i - 150; count++; }
    }
    /* 单点或相邻两点有明确位置；多分支、全黑与探头间隙不参与纠偏。 */
    mid_valid = count == 1 || mid_mask == 3 || mid_mask == 6 || mid_mask == 12;
    mid_error = mid_valid ? sum / count : 0;
}

void sensor_init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /*
     * 5 路输入上拉：
     * 按本车从车头观察的左右顺序：模块 OUT5、OUT4、OUT3、OUT2、OUT1
     * 分别接 PA0、PA1、PA2、PA3、PA4。
     * 这些脚是 3.3 V GPIO，传感器输出也必须限制在 0~3.3 V。
     * SENSOR_BLACK_LEVEL 决定“黑线时输出高还是低”，需要实测确认。
     */
    GPIO_StructInit(&g);
    g.GPIO_Pin  = SENSOR_PIN_ALL;
    g.GPIO_Mode = GPIO_Mode_IPU;    /* 输入上拉 */
    GPIO_Init(SENSOR_PORT, &g);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    g.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOB, &g); /* 输入上拉；PB12为车体最左，PB15为最右 */
}

uint8_t front_sample_now; /* 本拍五路实际黑线位图 */
uint8_t sensor_sample(void)
{
    /* 前排只读一次端口快照。保留前两拍做逐位多数表决。 */
    static uint8_t older, previous, initialized;
    uint16_t in = GPIO_ReadInputData(SENSOR_PORT);
    uint8_t raw_now = 0, raw, i;

    for (i = 0; i < 5; i++) {
        uint8_t bit = (in & SENSOR_PIN[i]) ? 1u : 0u;
        /* 归一化为"是否压线(黑)"：bit == SENSOR_BLACK_LEVEL 表示该路压线 */
        uint8_t on = (bit == SENSOR_BLACK_LEVEL);
        if (on) {
            raw_now |= (uint8_t)(1u << i); /* 当前采样的压线位图 */
        }
    }

    front_sample_now = raw_now;
    if (!initialized) {
        older = previous = raw_now;
        initialized = 1;
    }
    raw = (older & previous) | (older & raw_now) | (previous & raw_now);
    older = previous;
    previous = raw_now;
    mid_update();
    return raw;
}

void sensor_select(sensor_t *s, uint8_t raw)
{
    uint8_t i, active = 0;
    /* 按当前要跟随的支路重新统计，误差、丢线和路口判断使用同一位图。 */
    for (i = 0; i < 5; i++) {
        if (raw & (uint8_t)(1u << i)) {
            active++;
        }
    }

    s->raw    = raw;
    s->active = active;

    /* 全白/宽黑区没有可靠横向位置，保留历史，由主程序限时恢复。 */
    if (active > 0u && active < 4u) {
        int16_t candidate = select_line(raw, s->last_error);
        int16_t jump = candidate - s->last_error;
        if (jump < 0) jump = -jump;
        /* 前排突然看到远处另一条线、而中排没有同一位置证据时，先不跟。
         * 窄线落在探头间隙后，旁边的平行线最容易在这时被误当成原线。 */
        if (jump > SENSOR_JUMP_LIMIT && !mid_valid) {
            /* 倒计时归零后若重新装载，会永远看不到持续有效的新线。
             * 这里改为累计同一线形出现的次数，前两拍抑制，第三拍接受。 */
            if (s->jump_mask != raw) {
                s->jump_mask = raw;
                s->jump_hold = 0;
            }
            if (s->jump_hold < SENSOR_JUMP_HOLD_TICKS) {
                s->jump_hold++;
                candidate = s->last_error;
            }
        } else s->jump_hold = 0;
        s->last_error = candidate;
    } else s->jump_hold = 0;
    s->error = s->last_error;
    s->lost = (active == 0u);
}
