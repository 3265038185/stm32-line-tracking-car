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
#include "logging.h"  /* 引入logging.h中的接口与类型。 */

/*
 * 【数据记录基础】日志数组的每个元素保存一个采样时刻的数据；
 * log_add_at() 写入下一个位置，log_dump_csv() 以逗号格式输出；
 * 达到 LOG_SIZE 后停止写入，防止数组越界破坏其他变量。
 */
#include "bluetooth.h"  /* 引入bluetooth.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

static log_sample_t s_log[LOG_SIZE];  /* 跨调用保留s_log[LOG_SIZE]。 */
static uint16_t     s_idx = 0;  /* 清零或复位下标。 */

void log_reset(void)  /* 接口用途：处理试验记录 log_reset。 */
{
    s_idx = 0;  /* 清零或复位下标。 */
}

/* time_ms 是相对测试起点的毫秒数。
 * cmd 是输入指令，speed_fl/fr 是前左/前右反馈，error 是循迹偏差。
 * s_idx 同时表示已有几条记录和下一条的下标；
 * 缓冲满后保留已有样本。 */
void log_add_at(uint32_t time_ms, int16_t cmd, int16_t speed_fl,
                int16_t speed_fr, int16_t error)  /* 接口用途：处理试验记录 log_add_at。 */
{
    if (s_idx >= LOG_SIZE) return;  /* 下标达到或超过LOG_SIZE时，结束本次调用，控制权交还调用者。 */
    s_log[s_idx].time_ms  = time_ms; /* 真实相对时刻 */
    s_log[s_idx].cmd      = cmd;  /* 设置s_log[s_idx].cmd，取值为cmd。 */
    s_log[s_idx].speed_fl = speed_fl;  /* 设置s_log[s_idx].speed_fl，取值为speed_fl。 */
    s_log[s_idx].speed_fr = speed_fr;  /* 设置s_log[s_idx].speed_fr，取值为speed_fr。 */
    s_log[s_idx].error    = error;  /* 从error复制当前值，供后续处理。 */
    s_idx++;  /* 下标加一。 */
}

/* 有符号数转字符串 */
static char *app_signed(char *p, int32_t v)  /* 接口用途：在文字末尾追加带符号数。 */
{
    char tmp[12];  /* 声明tmp[12]。 */
    uint8_t n = 0;  /* 清零或复位n。 */
    if (v < 0) { *p++ = '-'; v = -v; }  /* v小于0时，p加一，计算并保存v。 */
    if (v == 0) tmp[n++] = '0';  /* v等于0时，tmp[n加一。 */
    while (v) { tmp[n++] = (char)('0' + (v % 10)); v /= 10; }  /* 条件为真就重复，条件失效后退出循环。 */
    while (n) *p++ = tmp[--n];  /* 条件为真就重复，条件失效后退出循环。 */
    return p;  /* 返回p。 */
}

void log_dump_csv(void)  /* 接口用途：处理试验记录 log_dump_csv。 */
{
    uint16_t i;  /* 声明i。 */
    char line[48];  /* 声明line[48]。 */
    char *p;  /* 声明p。 */

    bluetooth_send_str("#t_ms,cmd,speed_fl,speed_fr,error\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
    for (i = 0; i < s_idx; i++) {  /* 按初值、继续条件和步进依次处理各项。 */
        p = line;  /* 设置p，取值为黑线。 */
        p = app_signed(p, (int32_t)s_log[i].time_ms);  *p++ = ',';  /* 在文字末尾追加带符号数，写入p，p加一。 */
        p = app_signed(p, s_log[i].cmd);               *p++ = ',';  /* 在文字末尾追加带符号数，写入p，p加一。 */
        p = app_signed(p, s_log[i].speed_fl);          *p++ = ',';  /* 在文字末尾追加带符号数，写入p，p加一。 */
        p = app_signed(p, s_log[i].speed_fr);          *p++ = ',';  /* 在文字末尾追加带符号数，写入p，p加一。 */
        p = app_signed(p, s_log[i].error);  /* 在文字末尾追加带符号数，写入p。 */
        *p++ = '\r'; *p++ = '\n'; *p = '\0';  /* p加一，p加一，计算并保存p。 */
        while (!bluetooth_tx_empty()) { /* 独立试验已停车，逐行导出 */ }
        bluetooth_send_str(line);  /* 追加串口文字，遇换行才提交整帧。 */
    }
    bluetooth_send_str("#END\r\n");  /* 追加串口文字，遇换行才提交整帧。 */
}
