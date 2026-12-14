/**
 ******************************************************************************
 * @file    bluetooth.h
 * @brief   USART3 调试接口（PB10/PB11），用于 USB 转 TTL 在线调参和读取遥测
 *           SPL 实现。
 ******************************************************************************
 */
#ifndef __BLUETOOTH_H  /* 未定义此宏时才编译下文。 */
#define __BLUETOOTH_H  /* 标记本头文件已展开或启用该编译选项。 */

/* 当前使用 USB 转 TTL。函数名中的 bluetooth 是历史名称。上位机命令走 USART3，电机命令走 USART1；串口号决定数据会发给谁。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

/* 初始化 USART3：PB10 TX、PB11 RX，默认 115200 8N1。 */
/* 本车电脑端用 USB 转 TTL。
 * USART3 是调试口，USART1 专供电机板；
 * 两个串口负责不同的数据。 */
void    bluetooth_init(void);  /* 接口用途：配置USB转串口的USART3。 */
/* s：以 '\0' 结尾的 C 字符串；拼到换行符后交给 TXE 中断异步发送。 */
void    bluetooth_send_str(const char *s);  /* 接口用途：追加串口文字，遇换行才提交整帧。 */
uint8_t bluetooth_tx_empty(void);  /* 接口用途：处理调试串口 bluetooth_tx_empty。 */
/* n：无符号整数；按十进制 ASCII 字符发送，不自动换行。 */
void    bluetooth_send_num(uint32_t n);  /* 接口用途：按十进制写入非负整数。 */
/* 发送一帧 FireWater/CSV：误差、转向输出、基础速度、左右目标速度。 */
void    bluetooth_send_firewater(int32_t error, int32_t steer,
                                 int32_t base, int32_t left_cmd,
                                 int32_t right_cmd);  /* 接口用途：向上位机提交五列数据。 */
/* 主循环调用；接收一行命令并修改运行时 PID 参数。 */
void    bluetooth_poll(void);  /* 接口用途：处理上位机命令与扫描结果。 */
uint8_t bluetooth_monitor_sonar(uint32_t tick);  /* 接口用途：处理调试串口 bluetooth_monitor_sonar。 */
/* SONAR ON 时上报绕障右看的侧向距离，单位 cm。 */
void    bluetooth_report_side(int16_t cm);  /* 接口用途：处理调试串口 bluetooth_report_side。 */
/* SONAR ON 时上报绕障扫掠一整趟的最近距离和角度。 */
void    bluetooth_report_sweep(int16_t cm, uint8_t deg);  /* 接口用途：处理调试串口 bluetooth_report_sweep。 */
uint8_t bluetooth_take_dump_request(void);  /* 接口用途：处理调试串口 bluetooth_take_dump_request。 */

#endif /* __BLUETOOTH_H */
