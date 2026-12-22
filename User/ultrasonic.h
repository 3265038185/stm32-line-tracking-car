/**
 ******************************************************************************
 * @file    ultrasonic.h
 * @brief   HC-SR04 超声波测距（避障，发挥/可选模块）
 *           Trig=PA5 输出，Echo=PC14 输入+EXTI(双边沿)，TIM2 微秒计时。
 *           主循环周期触发，距离超时返回0。
 ******************************************************************************
 */
#ifndef __ULTRASONIC_H  /* 未定义此宏时才编译下文。 */
#define __ULTRASONIC_H  /* 标记本头文件已展开或启用该编译选项。 */

/* 主程序按控制节拍轮询。新距离以厘米为单位；本拍没有新结果和本次测量没有回波是两种情况，调用者需区分，不能把它们当成零厘米障碍。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

/* 初始化 PA5、PC14、TIM2、EXTI14 和 NVIC。 */
void     ultrasonic_init(void);  /* 接口用途：设置测距引脚、微秒计时器与外部中断。 */
/* 发出约 10 us 的 Trig 高脉冲，启动一次测距。 */
void     ultrasonic_trigger(void);  /* 接口用途：发出测距触发脉冲。 */
int16_t  ultrasonic_poll(uint32_t tick); /* 每控制周期调用，-1表示本拍没有新结果 */
/* 返回最近一次距离，单位 cm；0 表示暂无有效结果。 */
uint16_t ultrasonic_get_distance_cm(void);  /* 接口用途：取最近的测距结果，单位厘米。 */
/* 处理 Echo 上升沿/下降沿，由 EXTI15_10_IRQHandler 调用。 */
void     ultrasonic_echo_exti_handler(void);  /* 接口用途：记录回波边沿并换算距离。 */

/* ---------------- SG90 舵机 / 超声波云台扫描 ---------------- */
/* 初始化 TIM3_CH1(PA6) 的 50 Hz PWM，并转到 SERVO_FRONT_DEG。 */
void     servo_init(void);  /* 接口用途：配置舵机PWM并执行上电动作。 */
/* 设置逻辑角度 0~180；SERVO_MIRROR=1 时内部翻转脉冲。 */
void     servo_set_angle(uint8_t deg);  /* 接口用途：设置舵机目标角。 */
uint8_t  servo_get_angle(void);  /* 接口用途：控制舵机 servo_get_angle。 */
/* 请求一次扫描；正在扫描时忽略。扫描在下一个控制拍开始。 */
void     servo_scan_request(void);  /* 接口用途：控制舵机 servo_scan_request。 */
uint8_t  servo_scan_active(void);  /* 接口用途：控制舵机 servo_scan_active。 */
/* 每 10 ms 控制拍调用；echo_cm 是本拍 ultrasonic_poll 的结果。 */
void     servo_scan_step(uint32_t now, int16_t echo_cm);  /* 接口用途：推进非阻塞扫描状态机。 */
/* 扫描完成一次返回 1 并清除标志；主程序据此发串口报告。 */
uint8_t  servo_scan_take_done(void);  /* 接口用途：控制舵机 servo_scan_take_done。 */
/* 最近一次扫描中距离最近的有效距离和对应角度；0 表示全程无有效回波。 */
uint16_t servo_scan_min_cm(void);  /* 接口用途：控制舵机 servo_scan_min_cm。 */
uint8_t  servo_scan_min_deg(void);  /* 接口用途：控制舵机 servo_scan_min_deg。 */

/* 行驶中的右侧雷达：allow=1 时才允许启动一次右看。
 * 非阻塞；扫描期间用 servo_at_front() 判断传感器是否还在正前。 */
void     servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow);  /* 接口用途：控制舵机 servo_radar_step。 */
uint8_t  servo_radar_active(void);  /* 接口用途：控制舵机 servo_radar_active。 */
uint8_t  servo_at_front(void);  /* 接口用途：控制舵机 servo_at_front。 */
/* 舵机已到绕障右看角度且停稳，本次侧向距离可信。 */
uint8_t  servo_side_ready(void);  /* 接口用途：控制舵机 servo_side_ready。 */
/* 绕障扫掠：180°(正前) ↔ 0°(正后) 连续慢扫，每趟完成一个周期。 */
void     servo_sweep_begin(uint32_t now);  /* 接口用途：启动右侧扫描。 */
void     servo_sweep_stop(uint32_t now);  /* 接口用途：停止侧扫并让探头回正。 */
int16_t  servo_sweep_step(uint32_t now, int16_t echo_cm);  /* 接口用途：处理当前回波并推进侧扫。 */
uint8_t  servo_sweep_active(void);  /* 接口用途：控制舵机 servo_sweep_active。 */
/* 扫掠期间的安全锁存：正前很近或右侧过近。 */
uint8_t  servo_sweep_checking(void);  /* 非零表示正前复测中，轮令必须保持为零。 */
uint8_t  servo_sweep_front_blocked(void);  /* 接口用途：控制舵机 servo_sweep_front_blocked。 */
/* 一趟结束返回1：正值为侧向有效距离，0表示证据不足，不能确认净空。 */
uint8_t  servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg);  /* 接口用途：控制舵机 servo_sweep_take_cycle。 */
/* 一次右看完成返回 1 并清除标志。 */
uint8_t  servo_radar_take_done(void);  /* 接口用途：控制舵机 servo_radar_take_done。 */
uint16_t servo_radar_min_cm(void);  /* 接口用途：控制舵机 servo_radar_min_cm。 */
uint8_t  servo_radar_min_deg(void);  /* 接口用途：控制舵机 servo_radar_min_deg。 */

#endif /* __ULTRASONIC_H */
