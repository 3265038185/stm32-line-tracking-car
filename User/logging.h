/**
 ******************************************************************************
 * @file    logging.h
 * @brief   数据记录模块 —— 记录编码器和 PWM，供 MATLAB 系统辨识
 *
 * 用途：把"输入（PWM/速度命令）"和"输出（编码器实测速度）"成对记录下来，
 *       通过串口导出 CSV，再用 MATLAB 的 System Identification Toolbox
 *       辨识电机模型、自动整定 PID 参数。
 *
 * 用法：控制周期里调用 log_add_at() 采样；需要导出时调用 log_dump_csv()。
 *
 * 
 ******************************************************************************
 */
#ifndef __LOGGING_H  /* 未定义此宏时才编译下文。 */
#define __LOGGING_H  /* 标记本头文件已展开或启用该编译选项。 */

/* 这组函数服务于阶跃实验。cmd 是施加的输入，speed_fl 和 speed_fr 是驱动板回传的编码器读数。正式行驶时的轨迹回放在 main.c 中单独保存。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

#define LOG_SIZE   800u      /* 最多保存 800 行；20 ms 一行时约 16 秒 */
#define LOG_SAMPLE_PERIOD_MS 20u  /* 相邻采样时间间隔，单位 ms */

typedef struct {  /* 为一组相关字段或取值定义类型。 */
    uint32_t time_ms;    /* 采样时刻，单位 ms */
    int16_t  cmd;        /* 输入命令，通常范围 -1000~1000 */
    int16_t  speed_fl;   /* 前左实测速度，单位为编码器 counts/采样周期 */
    int16_t  speed_fr;   /* 前右实测速度，单位同 speed_fl */
    int16_t  error;      /* 采样时的循迹误差 */
} log_sample_t;

/* 清空有效行数，从第 0 行重新记录。 */
/* 复位写入位置，旧数据从逻辑上作废。
 * 下一次实验从数组第一个元素重新记录。 */
void     log_reset(void);  /* 接口用途：处理试验记录 log_reset。 */
/* time_ms：由真实计时器提供的相对时间，不能用估算循环代替。 */
void     log_add_at(uint32_t time_ms, int16_t cmd, int16_t speed_fl,
                    int16_t speed_fr, int16_t error);  /* 接口用途：处理试验记录 log_add_at。 */
/* 通过串口输出 CSV 表头及每一行数据。 */
void     log_dump_csv(void);  /* 接口用途：处理试验记录 log_dump_csv。 */

#endif /* __LOGGING_H */
