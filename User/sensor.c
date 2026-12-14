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
 *   e<0 线在左，e>0 线在右。分离的黑线先选支路，再求该线簇的中心。
 *
 * 异常处理：
 *   - 全白丢线（active==0）：保持上次误差并置丢线标志，由上层降速处理；
 *   - 四路或五路见黑：宽区位置不可靠，沿用历史误差，交由路线逻辑判定。
 *
 * SPL 实现。状态：已编译通过（0 错误），未实测；有效电平待标定。
 ******************************************************************************
 */
/* 初学者导读
 * 五位位图的最低位代表车头左端。读调试数据时先确认是物理采样还是选线后的结果；两个不相邻的黑点可能属于两条支路，直接平均会得到一条并不存在的中央线。全白时必须同时查看 lost。
 */
#include "sensor.h"  /* 引入sensor.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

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
static const uint16_t SENSOR_PIN[5] = {  /* 计算并保存SENSOR_PIN[5]。 */
    SENSOR1_PIN, SENSOR2_PIN, SENSOR3_PIN, SENSOR4_PIN, SENSOR5_PIN
};

/* 将连续的有效探头划为一组，选择距上次位置最近的一组。
 * 距离相同时保留旧位置，不用从左到右的扫描次序决定转向。
 * 这是局部连续性推断，不能保证在真实交叉口选择指定路线。 */
static int16_t select_line(uint8_t raw, int16_t previous)  /* 接口用途：从分开的线簇中挑选跟踪目标。 */
{
    uint8_t i = 0, first, last;  /* 计算并保存i。 */
    int16_t candidate, distance, best_distance = 1000, best = previous;  /* 计算并保存best_distance。 */
    uint8_t tie = 0;  /* 清零或复位tie。 */
    while (i < 5u) {  /* 条件为真就重复，条件失效后退出循环。 */
        if (!(raw & (1u << i))) { i++; continue; }  /* 按位检查指定信号，依据结果决定是否执行，i加一，跳过本轮剩余工作。 */
        first = i;  /* 设置first，取值为i。 */
        while (i < 5u && (raw & (1u << i))) i++;  /* 条件为真就重复，条件失效后退出循环。 */
        last = i - 1u;  /* 计算并保存上次。 */
        /* first 和 last 是这簇黑点的左右端下标。
         * 下标 2 在车头中央。
         * 例如只有下标 1 亮时误差为 -100；
         * 下标 1 和 2 同时亮时取中点 -50。 */
        candidate = (int16_t)(((int16_t)first + last - 4) * SENSOR_ERROR_SCALE / 2);  /* 计算并保存候选线位。 */
        distance = candidate - previous;  /* 计算并保存距离。 */
        if (distance < 0) distance = -distance;  /* 距离小于0时，计算并保存距离。 */
        if (distance < best_distance) {  /* 距离小于best_distance时。 */
            best_distance = distance;  /* 设置best_distance，取值为距离。 */
            best = candidate;  /* 设置最接近的历史点，取值为候选线位。 */
            tie = 0;  /* 清零或复位tie。 */
        } else if (distance == best_distance) {  /* 前面分支未命中，距离等于best_distance时。 */
            tie = 1;  /* 将tie置为1。 */
        }
    }
    return tie ? previous : best;  /* 返回按条件选择两个候选值之一。 */
}

uint8_t mid_mask, mid_valid;  /* 声明中排四路位图、中排线形有效标志。 */
int16_t mid_error;  /* 声明中排横向偏差。 */

static void mid_update(void)  /* 接口用途：对中排四路做三次多数表决。 */
{
    static uint8_t older, previous;  /* 跨调用保留older、上次。 */
    uint8_t sample = (uint8_t)((GPIO_ReadInputData(GPIOB) >> 12) & 15u);  /* 右移折算到输出量级，写入采样值。 */
    uint8_t i, count = 0;  /* 清零或复位有效项数。 */
    int16_t sum = 0;  /* 清零或复位sum。 */
    if (!MID_BLACK_LEVEL) sample ^= 15u;  /* MID_BLACK_LEVEL为零时，采样值翻转掩码指定的位。 */
    /* 对每一位分别表决。
     * 三个读数任意两个都是 1，结果就是 1。
     * 例如同一个探头依次读到 1、0、1，本拍仍判它压到了黑线。 */
    mid_mask = (older & previous) | (previous & sample) | (older & sample);  /* 计算并保存中排四路位图。 */
    older = previous;  /* 设置older，取值为上次。 */
    previous = sample;  /* 设置上次，取值为采样值。 */
    for (i = 0; i < 4; ++i) {  /* 按初值、继续条件和步进依次处理各项。 */
        /* 前五路为 -200/-100/0/+100/+200；按安装位置，中排四路
         * 分别落在相邻两前探头之间，暂取中点 -150/-50/+50/+150。 */
        if (mid_mask & (1u << i)) { sum += 100 * (int)i - 150; count++; }  /* 按位检查指定信号，依据结果决定是否执行，sum累加右侧增量，有效项数加一。 */
    }
    /* 单点或相邻两点有明确位置；多分支、全黑与探头间隙不参与纠偏。 */
    mid_valid = count == 1 || mid_mask == 3 || mid_mask == 6 || mid_mask == 12;  /* 计算并保存中排线形有效标志。 */
    mid_error = mid_valid ? sum / count : 0;  /* 设置中排横向偏差，取值为按条件选择两个候选值之一。 */
}

void sensor_init(void)  /* 接口用途：把两排探头配置为输入。 */
{
    GPIO_InitTypeDef g;  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */

    /*
     * 5 路输入上拉：
     * 按本车从车头观察的左右顺序：模块 OUT5、OUT4、OUT3、OUT2、OUT1
     * 分别接 PA0、PA1、PA2、PA3、PA4。
     * 这些脚是 3.3 V GPIO，传感器输出也必须限制在 0~3.3 V。
     * SENSOR_BLACK_LEVEL 决定“黑线时输出高还是低”，需要实测确认。
     */
    GPIO_StructInit(&g);  /* 用缺省值初始化引脚配置。 */
    g.GPIO_Pin  = SENSOR_PIN_ALL;  /* 设置待配置引脚，取值为SENSOR_PIN_ALL。 */
    g.GPIO_Mode = GPIO_Mode_IPU;    /* 输入上拉 */
    GPIO_Init(SENSOR_PORT, &g);  /* 应用引脚配置。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);  /* 配置外设时钟，访问寄存器前先确保时钟已开启。 */
    g.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;  /* 计算并保存待配置引脚。 */
    GPIO_Init(GPIOB, &g); /* 输入上拉；PB12为车体最左，PB15为最右 */
}

uint8_t front_sample_now; /* 本拍五路实际黑线位图 */
uint8_t sensor_sample(void)  /* 接口用途：同时获取前排并更新中排滤波。 */
{
    /* 前排只读一次端口快照。保留前两拍做逐位多数表决。 */
    static uint8_t older, previous, initialized;  /* 跨调用保留older、上次、initialized。 */
    uint16_t in = GPIO_ReadInputData(SENSOR_PORT);  /* 读取整个GPIO端口的电平快照，写入in。 */
    uint8_t raw_now = 0, raw, i;  /* 计算并保存当前电平归一化结果。 */

    for (i = 0; i < 5; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        uint8_t bit = (in & SENSOR_PIN[i]) ? 1u : 0u;  /* 按条件选择两个候选值之一，写入bit。 */
        /* 归一化为"是否压线(黑)"：bit == SENSOR_BLACK_LEVEL 表示该路压线 */
        uint8_t on = (bit == SENSOR_BLACK_LEVEL);  /* 计算并保存on。 */
        if (on) {  /* on非零时。 */
            raw_now |= (uint8_t)(1u << i); /* 当前采样的压线位图 */
        }
    }

    front_sample_now = raw_now;  /* 设置本拍未经滤波的五路读数，取值为当前电平归一化结果。 */
    if (!initialized) {  /* initialized为零时。 */
        older = previous = raw_now;  /* 计算并保存older。 */
        initialized = 1;  /* 将initialized置为1。 */
    }
    raw = (older & previous) | (older & raw_now) | (previous & raw_now);  /* 计算并保存探头位图。 */
    older = previous;  /* 设置older，取值为上次。 */
    previous = raw_now;  /* 设置上次，取值为当前电平归一化结果。 */
    mid_update();  /* 对中排四路做三次多数表决。 */
    return raw;  /* 返回探头位图。 */
}

void sensor_select(sensor_t *s, uint8_t raw)  /* 接口用途：从当前位图计算线位、偏差和丢线标志。 */
{
    uint8_t i, active = 0;  /* 清零或复位见黑探头数。 */
    /* 按当前要跟随的支路重新统计，误差、丢线和路口判断使用同一位图。 */
    for (i = 0; i < 5; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        if (raw & (uint8_t)(1u << i)) {  /* 按位检查指定信号，依据结果决定是否执行。 */
            active++;  /* 见黑探头数加一。 */
        }
    }

    s->raw    = raw;  /* 从raw复制当前值，供后续处理。 */
    s->active = active;  /* 从active复制当前值，供后续处理。 */

    /* 全白/宽黑区没有可靠横向位置，保留历史，由主程序限时恢复。 */
    if (active > 0u && active < 4u) {  /* 所列条件同时成立时。 */
        int16_t candidate = select_line(raw, s->last_error);  /* 从分开的线簇中挑选跟踪目标，写入候选线位。 */
        int16_t jump = candidate - s->last_error;  /* 计算并保存线位跳变量。 */
        if (jump < 0) jump = -jump;  /* 线位跳变量小于0时，计算并保存线位跳变量。 */
        /* 前排突然看到远处另一条线、而中排没有同一位置证据时，先不跟。
         * 窄线落在探头间隙后，旁边的平行线最容易在这时被误当成原线。 */
        if (jump > SENSOR_JUMP_LIMIT && !mid_valid) {  /* 所列条件同时成立时。 */
            /* 倒计时归零后若重新装载，会永远看不到持续有效的新线。
             * 这里改为累计同一线形出现的次数，前两拍抑制，第三拍接受。 */
            if (s->jump_mask != raw) {  /* 待确认的位图不等于探头位图时。 */
                s->jump_mask = raw;  /* 设置待确认的位图，取值为探头位图。 */
                s->jump_hold = 0;  /* 清零或复位跳变抑制计数。 */
            }
            if (s->jump_hold < SENSOR_JUMP_HOLD_TICKS) {  /* 跳变抑制计数小于SENSOR_JUMP_HOLD_TICKS时。 */
                s->jump_hold++;  /* 跳变抑制计数加一。 */
                candidate = s->last_error;  /* 设置候选线位，取值为最近有效偏差。 */
            }
        } else s->jump_hold = 0;  /* 前面分支未命中，清零或复位跳变抑制计数。 */
        s->last_error = candidate;  /* 设置最近有效偏差，取值为候选线位。 */
    } else s->jump_hold = 0;  /* 前面分支未命中，清零或复位跳变抑制计数。 */
    s->error = s->last_error;  /* 设置偏差，取值为最近有效偏差。 */
    s->lost = (active == 0u);  /* 计算并保存丢线状态。 */
}
