/**
 ******************************************************************************
 * @file    ultrasonic.h
 * @brief   HC-SR04 超声波测距（避障，发挥/可选模块）
 *           Trig=PA5 输出，Echo=PC14 输入+EXTI(双边沿)，TIM2 微秒计时。
 *           主循环周期触发，距离超时返回0。
 ******************************************************************************
 */
#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

/* 主程序按控制节拍轮询。新距离以厘米为单位；本拍没有新结果和本次测量没有回波是两种情况，调用者需区分，不能把它们当成零厘米障碍。 */

#include "stm32f10x.h"

/* 初始化 PA5、PC14、TIM2、EXTI14 和 NVIC。 */
void     ultrasonic_init(void);
/* 发出约 10 us 的 Trig 高脉冲，启动一次测距。 */
void     ultrasonic_trigger(void);
int16_t  ultrasonic_poll(uint32_t tick); /* 每控制周期调用，-1表示本拍没有新结果 */
/* 返回最近一次距离，单位 cm；0 表示暂无有效结果。 */
uint16_t ultrasonic_get_distance_cm(void);
/* 处理 Echo 上升沿/下降沿，由 EXTI15_10_IRQHandler 调用。 */
void     ultrasonic_echo_exti_handler(void);

/* ---------------- SG90 舵机 / 超声波云台扫描 ---------------- */
/* 初始化 TIM3_CH1(PA6) 的 50 Hz PWM，并转到 SERVO_FRONT_DEG。 */
void     servo_init(void);
/* 设置逻辑角度 0~180；SERVO_MIRROR=1 时内部翻转脉冲。 */
void     servo_set_angle(uint8_t deg);
uint8_t  servo_get_angle(void);
/* 请求一次扫描；正在扫描时忽略。扫描在下一个控制拍开始。 */
void     servo_scan_request(void);
uint8_t  servo_scan_active(void);
/* 每 10 ms 控制拍调用；echo_cm 是本拍 ultrasonic_poll 的结果。 */
void     servo_scan_step(uint32_t now, int16_t echo_cm);
/* 扫描完成一次返回 1 并清除标志；主程序据此发串口报告。 */
uint8_t  servo_scan_take_done(void);
/* 最近一次扫描中距离最近的有效距离和对应角度；0 表示全程无有效回波。 */
uint16_t servo_scan_min_cm(void);
uint8_t  servo_scan_min_deg(void);

/* 行驶中的右侧雷达：allow=1 时才允许启动一次右看。
 * 非阻塞；扫描期间用 servo_at_front() 判断传感器是否还在正前。 */
void     servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow);
uint8_t  servo_radar_active(void);
uint8_t  servo_at_front(void);
/* 舵机已到绕障右看角度且停稳，本次侧向距离可信。 */
uint8_t  servo_side_ready(void);
/* 绕障扫掠：180°(正前) ↔ 0°(正后) 连续慢扫，每趟完成一个周期。 */
void     servo_sweep_begin(uint32_t now);
void     servo_sweep_stop(uint32_t now);
int16_t  servo_sweep_step(uint32_t now, int16_t echo_cm);
uint8_t  servo_sweep_active(void);
/* 扫掠期间的安全锁存：正前很近或右侧过近。 */
uint8_t  servo_sweep_front_blocked(void);
/* 一趟结束返回1：正值为侧向有效距离，0表示证据不足，不能确认净空。 */
uint8_t  servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg);
/* 一次右看完成返回 1 并清除标志。 */
uint8_t  servo_radar_take_done(void);
uint16_t servo_radar_min_cm(void);
uint8_t  servo_radar_min_deg(void);

#endif /* __ULTRASONIC_H */
