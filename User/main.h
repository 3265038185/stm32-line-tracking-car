/**
 ******************************************************************************
 * @file    main.h
 * @brief   主程序公共头：统一包含、模块声明、全局控制状态。
 *           SPL 实现。
 ******************************************************************************
 */
#ifndef __MAIN_H  /* 未定义此宏时才编译下文。 */
#define __MAIN_H  /* 标记本头文件已展开或启用该编译选项。 */

/* car_state_t 把一次运行所需的多个模块状态放在一起。传入 &g_car.pid 就是把本车 PID 状态的地址交给函数；函数更新后，下一拍会读到新值。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */
#include "at8236.h"  /* 引入at8236.h中的接口与类型。 */
#include "sensor.h"  /* 引入sensor.h中的接口与类型。 */
#include "pid.h"  /* 引入pid.h中的接口与类型。 */
#include "ultrasonic.h"  /* 引入ultrasonic.h中的接口与类型。 */
#include "odometry.h"  /* 引入odometry.h中的接口与类型。 */
#include "pace.h"          /* 分段轮速换算与计时。 */
#include "tracklogic.h"  /* 引入tracklogic.h中的接口与类型。 */
#include "avoid.h"  /* 引入avoid.h中的接口与类型。 */
#include "oled.h"  /* 引入oled.h中的接口与类型。 */
#if USE_BLUETOOTH  /* 编译时选择对应实现。 */
#include "bluetooth.h"  /* 引入bluetooth.h中的接口与类型。 */
#endif  /* 结束条件编译范围。 */

/*
 * 初学者知识：头文件通常只放“声明”，源文件放“实现”。
 * 这样多个 .c 文件可以共享同一个函数和结构体定义。
 * extern 表示 g_car 在别的 .c 文件中真正分配了存储空间。
 */

/* 保留全程最大的单次轮令跳变，即使当时的轨迹已经被环形缓冲区覆盖也能查看。
 * 这是软件指令的变化量，硬件是否真的达到目标还要看编码器。 */
typedef struct {
    uint32_t time_ms;          /* 距第一条非零轮令的时间。 */
    uint16_t peak;             /* 左、右指令变化绝对值取较大者。 */
    int16_t prior_l, prior_r;  /* 上一控制拍。 */
    int16_t from_l, from_r;    /* 峰值出现前。 */
    int16_t to_l, to_r;        /* 峰值出现后。 */
    uint8_t route, avoid, front; /* 当时的路线编号、避障阶段和前排位图。 */
} motion_record_t;

/* 全局控制状态 */
typedef struct {  /* 为一组相关字段或取值定义类型。 */
    /* g_car 集中保存模块状态。
     * g_car.sensor 对应本拍前排读数，g_car.odom 累计里程，g_car.track 记运行阶段，g_car.avoid 记绕障动作进行到哪一步。 */
    sensor_t  sensor;  /* 声明探头。 */
    pid_t     pid;            /* 转向环（外环，位置式 PD+I） */
    odom_t    odom;  /* 声明odom。 */
    pace_t    pace;         /* 保存本次运行实测的轮速系数，复位后从原速重新标定。 */
    track_t   track;  /* 声明track。 */
    avoid_t   avoid;  /* 声明避障。 */
    motion_record_t motion;  /* 上电清零，停车后可发 MOTION 查询。 */
    uint32_t  path_matches;  /* 本次上电找到有效前排历史的控制周期数 */
    uint32_t  path_resumed;  /* 上述周期中，经中排确认、采用转向前历史的次数 */
    uint32_t missed_ticks;  /* 主循环错过的10ms周期总数 */
    uint16_t max_control_us; /* 测得的最长控制执行时间，单位微秒 */
} car_state_t;

extern car_state_t g_car;  /* 声明整车状态。 */

/* 外设/时钟初始化 */
void afio_remap_config(void);   /* 关 JTAG（释放 PB4）、I2C1 重映射（OLED） */
void gpio_led_init(void);  /* 接口用途：配置指示灯输出。 */
void systick_init(void);        /* SysTick 每1ms采样，每10ms控制 */
void nvic_config(void);         /* NVIC 优先级分组 */

/* 声光提示 */
void signal_led_on(void);  /* 接口用途：点亮低电平有效的指示灯。 */

#endif /* __MAIN_H */
