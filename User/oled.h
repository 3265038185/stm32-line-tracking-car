/**
 ******************************************************************************
 * @file    oled.h
 * @brief   0.96" OLED (SSD1306, I2C1 重映射 PB8/PB9) 显示（发挥/可选）
 *           SPL 实现，含最小 SSD1306 驱动与 5x7 字库。
 *           OLED 为可选显示模块，正式程序会周期性显示循迹状态。
 ******************************************************************************
 */
#ifndef __OLED_H  /* 未定义此宏时才编译下文。 */
#define __OLED_H  /* 标记本头文件已展开或启用该编译选项。 */

/* 屏幕以页和列定位像素，应用层只需传要显示的数值或字符串。停车原因由控制逻辑传给屏幕，显示函数本身不会驱动电机。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

/* 初始化 I2C1、SSD1306 控制器和显示参数。 */
void oled_init(void);  /* 接口用途：初始化屏幕并执行一次物理清屏。 */
/* 空闲时执行一次短传输。显示函数只提交最新内容，不等待总线。 */
void oled_service(void);  /* 接口用途：在控制间隙刷新最多两个字符。 */
/* 清空四行文字。 */
void oled_clear(void);  /* 接口用途：清除待显示的文字。 */
void oled_show_encoder_jump(uint32_t l0, uint32_t l1, uint32_t r0, uint32_t r1);  /* 接口用途：更新显示 oled_show_encoder_jump。 */
/* line1/line2：以 '\0' 结尾的字符串，显示在两行中。 */
/* 参数是两条以零字符结尾的字符串。
 * 例如第一行 STOP，第二行 NO LINE，表示避障回线搜索结束仍缺少可信的原线。 */
/* 终点四行依次为 STOP END、双轮估算中心路程（米）、耗时（秒）和速度标定值。 */
void oled_show_result(uint32_t elapsed_ms, uint32_t distance_mm, uint16_t gain_milli);
void oled_show_status(const char *line1, const char *line2);  /* 接口用途：提交两行状态文字。 */
/* 停车后一次性显示故障现场；每项最多显示9999。 */
void oled_show_avoid_fault(const char *reason, uint32_t stage,
    uint32_t queries, uint32_t frames, uint32_t bytes, uint32_t errors,
    int16_t left, int16_t right);  /* 接口用途：更新显示 oled_show_avoid_fault。 */
/* error：循迹误差；speed_l/speed_r：左右目标轮速。 */
void oled_show_ring(const char *label);  /* 接口用途：提交当前路线阶段。 */
void oled_show_tuning(int16_t error, int16_t speed_l, int16_t speed_r);  /* 接口用途：更新显示 oled_show_tuning。 */
/* 绕障右看时显示侧向距离、避障阶段和舵机目标角。 */
void oled_show_side(int16_t cm, uint8_t stage, uint8_t angle);  /* 接口用途：更新显示 oled_show_side。 */
/* 正常循迹/接近障碍时显示超声波距离、避障阶段和前排误差。 */
void oled_show_distance(uint16_t cm, uint8_t stage, int16_t error, uint8_t mask,
                       uint8_t flags, uint8_t centered, uint8_t raw,
                       uint8_t at_front, uint8_t servo_angle);  /* 接口用途：更新显示 oled_show_distance。 */

#endif /* __OLED_H */
