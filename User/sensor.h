/**
 ******************************************************************************
 * @file    sensor.h
 * @brief   5 路 TCRT5000 数字量循迹传感器读取 + 加权误差
 *           SPL 实现。
 ******************************************************************************
 */
#ifndef __SENSOR_H  /* 未定义此宏时才编译下文。 */
#define __SENSOR_H  /* 标记本头文件已展开或启用该编译选项。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

typedef struct {  /* 为一组相关字段或取值定义类型。 */
    uint8_t raw;        /* bit0~bit4：每一位表示对应传感器是否压线 */
    uint8_t active;     /* 当前压线通道数，范围 0~5 */
    int16_t error;      /* 加权误差，约 -200~200；负表示线在探头左侧，正表示线在右侧 */
    uint8_t lost;       /* 1 表示五路都没有检测到黑线 */
    int16_t last_error; /* 最近一次有效误差，丢线时保持 */
    uint8_t  jump_mask; /* 候选窄线，持续同一位置才能解除毛刺保护 */
    uint8_t  jump_hold; /* 远跳选线的保持拍数，见 SENSOR_JUMP_HOLD_TICKS */
} sensor_t;

/* 中排从车体左向右为bit0..3；有效位置以探头间距近似归一化。 */
extern uint8_t mid_mask, mid_valid;  /* 声明中排四路位图、中排线形有效标志。 */
extern int16_t mid_error;  /* 声明中排横向偏差。 */

/* 配置前排和中排的 GPIO 输入，具体引脚由 car_config.h 定义。 */
void     sensor_init(void);  /* 接口用途：把两排探头配置为输入。 */
/* 读两排探头，返回滤波后的前排位图。例：0x04 只有 bit2 置位，表示中央探头压线。 */
extern uint8_t front_sample_now;  /* 声明本拍未经滤波的五路读数。 */
uint8_t  sensor_sample(void);  /* 接口用途：同时获取前排并更新中排滤波。 */
/* 先用 sensor_sample 采集并过滤 GPIO 输入，随后用选定的 mask 更新 s 中的误差和丢线状态。
 * 函数写入调用者传入的结构体。 */
void     sensor_select(sensor_t *s, uint8_t mask);  /* 接口用途：从当前位图计算线位、偏差和丢线标志。 */
#endif /* __SENSOR_H */
