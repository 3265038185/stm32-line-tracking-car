/**
 ******************************************************************************
 * @file    main.h
 * @brief   主程序公共头：统一包含、模块声明、全局控制状态。
 *           SPL 实现。
 ******************************************************************************
 */
#ifndef __MAIN_H
#define __MAIN_H

/* car_state_t 把一次运行所需的多个模块状态放在一起。传入 &g_car.pid 就是把本车 PID 状态的地址交给函数；函数更新后，下一拍会读到新值。 */

#include "stm32f10x.h"
#include "car_config.h"
#include "at8236.h"
#include "sensor.h"
#include "pid.h"
#include "ultrasonic.h"
#include "odometry.h"
#include "tracklogic.h"
#include "avoid.h"
#include "oled.h"
#if USE_BLUETOOTH
#include "bluetooth.h"
#endif

/*
 * 初学者知识：头文件通常只放“声明”，源文件放“实现”。
 * 这样多个 .c 文件可以共享同一个函数和结构体定义。
 * extern 表示 g_car 在别的 .c 文件中真正分配了存储空间。
 */

/* 全局控制状态 */
typedef struct {
    /* g_car 集中保存模块状态。
     * g_car.sensor 对应本拍前排读数，g_car.odom 累计里程，g_car.track 记运行阶段，g_car.avoid 记绕障动作进行到哪一步。 */
    sensor_t  sensor;
    pid_t     pid;            /* 转向环（外环，位置式 PD+I） */
    odom_t    odom;
    track_t   track;
    avoid_t   avoid;
    uint32_t  path_matches;  /* 本次上电找到有效前排历史的控制周期数 */
    uint32_t  path_resumed;  /* 上述周期中，经中排确认、采用转向前历史的次数 */
    uint32_t missed_ticks;  /* 主循环错过的10ms周期总数 */
    uint16_t max_control_us; /* 测得的最长控制执行时间，单位微秒 */
} car_state_t;

extern car_state_t g_car;

/* 外设/时钟初始化 */
void afio_remap_config(void);   /* 关 JTAG（释放 PB4）、I2C1 重映射（OLED） */
void gpio_led_init(void);
void systick_init(void);        /* SysTick 每1ms采样，每10ms控制 */
void nvic_config(void);         /* NVIC 优先级分组 */

/* 声光提示 */
void signal_led_on(void);

#endif /* __MAIN_H */
