/**
 ******************************************************************************
 * @file    logging.c
 * @brief   数据记录：把 (输入命令, 编码器实测速度) 成对存下来，导出 CSV。
 *           导出格式（每行一条，逗号分隔）：
 *               t_ms,cmd,speed_fl,speed_fr,error
 *           用蓝牙/串口助手接收，存成 .csv 后用 MATLAB 做系统辨识。
 *
 * 
 ******************************************************************************
 */
/* 初学者导读
 * 车上记录的时间和主循环打印到电脑的时间含义不同。分析丢线和换向应按采样顺序查看相邻记录，不根据导出 CSV 时电脑接收两行之间的间隔估计车速。
 */
#include "logging.h"

/*
 * 【数据记录基础】日志数组的每个元素保存一个采样时刻的数据；
 * log_add_at() 写入下一个位置，log_dump_csv() 以逗号格式输出；
 * 达到 LOG_SIZE 后停止写入，防止数组越界破坏其他变量。
 */
#include "bluetooth.h"
#include "car_config.h"

static log_sample_t s_log[LOG_SIZE];
static uint16_t     s_idx = 0;

void log_reset(void)
{
    s_idx = 0;
}

/* time_ms 是相对测试起点的毫秒数。
 * cmd 是输入指令，speed_fl/fr 是前左/前右反馈，error 是循迹偏差。
 * s_idx 同时表示已有几条记录和下一条的下标；
 * 缓冲满后保留已有样本。 */
void log_add_at(uint32_t time_ms, int16_t cmd, int16_t speed_fl,
                int16_t speed_fr, int16_t error)
{
    if (s_idx >= LOG_SIZE) return;
    s_log[s_idx].time_ms  = time_ms; /* 真实相对时刻 */
    s_log[s_idx].cmd      = cmd;
    s_log[s_idx].speed_fl = speed_fl;
    s_log[s_idx].speed_fr = speed_fr;
    s_log[s_idx].error    = error;
    s_idx++;
}

/* 有符号数转字符串 */
static char *app_signed(char *p, int32_t v)
{
    char tmp[12];
    uint8_t n = 0;
    if (v < 0) { *p++ = '-'; v = -v; }
    if (v == 0) tmp[n++] = '0';
    while (v) { tmp[n++] = (char)('0' + (v % 10)); v /= 10; }
    while (n) *p++ = tmp[--n];
    return p;
}

void log_dump_csv(void)
{
    uint16_t i;
    char line[48];
    char *p;

    bluetooth_send_str("#t_ms,cmd,speed_fl,speed_fr,error\r\n");
    for (i = 0; i < s_idx; i++) {
        p = line;
        p = app_signed(p, (int32_t)s_log[i].time_ms);  *p++ = ',';
        p = app_signed(p, s_log[i].cmd);               *p++ = ',';
        p = app_signed(p, s_log[i].speed_fl);          *p++ = ',';
        p = app_signed(p, s_log[i].speed_fr);          *p++ = ',';
        p = app_signed(p, s_log[i].error);
        *p++ = '\r'; *p++ = '\n'; *p = '\0';
        while (!bluetooth_tx_empty()) { /* 独立试验已停车，逐行导出 */ }
        bluetooth_send_str(line);
    }
    bluetooth_send_str("#END\r\n");
}
