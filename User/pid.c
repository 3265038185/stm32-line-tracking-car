/**
 ******************************************************************************
 * @file    pid.c
 * @brief   循迹转向位置式 PID/PD 控制器，Q8 定点实现。
 *
 * 本工程的目标值固定为 0：传感器误差为 0 表示车在黑线中央。
 * 混速时 steer 表示右轮比基础速度增加的量。左右目标相差 2 × steer：
 *   左轮 = base - steer，右轮 = base + steer。
 *
 * 参考 PID 教程采用以下实用策略：
 *   1. 小误差死区：减少黑线边缘抖动；
 *   2. 积分分离：只有误差较小时才累加积分，急弯/丢线时清除积分；
 *   3. 积分限幅：防止积分项无限增长；
 *   4. 输出限幅：防止转向修正超过速度范围；
 *   5. 输出低通：减小传感器抖动造成的突然转向。
 *
 * 采样周期由 main.c 固定为 CONTROL_PERIOD_MS=10 ms。
 * 因此 Kd 是“每个采样周期的误差变化增益”，更换采样周期后必须重新整定。
 ******************************************************************************
 */
/* 初学者导读
 * 阅读 pid_step 时分清三种量：error 是探头位置刻度，output_q8 是尚未除以256的乘积和，返回值是给混速器的修正量。err_last 保存死区处理后的误差；output_last 保存滤波后的输出。二者更新的位置不能交换。
 */
#include "pid.h"  /* 引入pid.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

/* 取绝对值，避免重复书写正负判断。 */
static int32_t pid_abs(int32_t v)  /* 接口用途：计算转向修正 pid_abs。 */
{
    return (v < 0) ? -v : v;  /* 按接口类型返回(v < 0) ? -v : v。 */
}

/* 将数值限制在闭区间 [min,max] 内。 */
static int32_t pid_clamp32(int32_t v, int32_t min_v, int32_t max_v)  /* 接口用途：把结果限制在允许范围内。 */
{
    if (v < min_v) return min_v;  /* v小于min_v时，返回min_v。 */
    if (v > max_v) return max_v;  /* v超过max_v时，返回max_v。 */
    return v;  /* 返回v。 */
}

void pid_reset_state(pid_t *p)  /* 接口用途：清除积分和上次误差，避免旧转向带到新阶段。 */
{
    /* 只清历史状态，不改变用户已经调好的三个增益。 */
    p->err_last = 0;  /* 清零或复位上一拍偏差。 */
    p->i_sum = 0;  /* 清零或复位累计偏差。 */
    p->output_last = 0;  /* 清零或复位上一拍滤波输出。 */
}

/* 参数 p 指向车上长期保存的控制器结构体。上电初始化和串口 RESET 都需要重装默认值；普通路口切换仅调用 reset_state，以保留调好的增益。 */
void pid_init(pid_t *p)  /* 接口用途：装入Q8增益并复位控制器。 */
{
    /* Q8 定点：保存值除以 256 才是实际增益。 */
    p->kp_q8 = PID_KP_Q8;  /* 设置比例系数Q8，取值为PID_KP_Q8。 */
    p->ki_q8 = PID_KI_Q8;  /* 设置积分系数Q8，取值为PID_KI_Q8。 */
    p->kd_q8 = PID_KD_Q8;  /* 设置微分系数Q8，取值为PID_KD_Q8。 */
    p->dead_zone = PID_DEAD_ZONE;  /* 设置p->dead_zone，取值为PID_DEAD_ZONE。 */
    p->i_max = PID_I_MAX;  /* 设置积分限值，取值为PID_I_MAX。 */
    p->out_max = PID_OUT_MAX;  /* 设置输出绝对值上限，取值为PID_OUT_MAX。 */
    p->out_filter_q8 = PID_OUT_FILTER_Q8;  /* 设置p->out_filter_q8，取值为PID_OUT_FILTER_Q8。 */
    pid_reset_state(p);  /* 清除积分和上次误差，避免旧转向带到新阶段。 */
}

/* 每拍调用一次才符合默认离散系数。输入 error 的单位是横向位置刻度，允许负值；返回有符号的控制器修正值。返回前会更新历史，因此不要为了打印再额外调用一次。 */
int16_t pid_step(pid_t *p, int32_t error)  /* 接口用途：计算本拍转向修正并更新PID历史。 */
{
    int32_t e;  /* 声明e。 */
    int32_t d_error;  /* 声明本拍误差变化。 */
    int32_t integral_term;  /* 声明integral_term。 */
    int32_t output_q8;  /* 声明尚未缩放的控制量。 */
    int32_t output;  /* 声明输出。 */
    uint16_t filter;  /* 声明新输出权重。 */

    /* 1. 死区：小于 dead_zone 的误差看作 0，避免直线段频繁换向。 */
    /* 输入保留正负号。左偏和右偏需要相反的差速；绝对值只用于判断阈值。 */
    e = error;  /* 设置e，取值为偏差。 */
    if (pid_abs(e) < p->dead_zone) e = 0;  /* 求出判断式，非零才执行分支，清零或复位e。 */

    /*
     * 2. 积分分离。
     * 教程中的关键思想是：急弯时比例/微分负责快速回线，积分不参与。
     * 不能只把 Ki 临时设为0而继续累加 i_sum，否则回线后仍会突然释放旧积分。
     */
    if (p->ki_q8 == 0) {  /* 积分系数Q8等于0时。 */
        p->i_sum = 0;  /* 清零或复位累计偏差。 */
    } else if (pid_abs(e) <= PID_I_ENABLE_THRESHOLD) {  /* 前面分支未命中，求出判断式，非零才执行分支。 */
        p->i_sum += e;  /* 累计偏差累加右侧增量。 */
        p->i_sum = pid_clamp32(p->i_sum, -p->i_max, p->i_max);  /* 把结果限制在允许范围内，写入累计偏差。 */
    } else {  /* 前面分支未命中。 */
        /* 大误差、急弯或刚丢线：清除积分，避免重新压线时过冲。 */
        p->i_sum = 0;  /* 清零或复位累计偏差。 */
    }

    /* 3. 微分项：误差变化越快，抑制动作越强。 */
    /* 同为右偏100：上一拍是0，本拍差值为+100；上一拍是200，差值为-100。
     * 因此 D 在偏差扩大时加强动作，在回中时抵消部分 P。 */
    /* err_last 是 RAM 中的有符号历史值。先减后更新；本式没有除以秒数，32/256 是按每次10 ms调用定义的离散增益。 */
    d_error = e - p->err_last;  /* 计算并保存本拍误差变化。 */

    /*
     * 4. Q8 定点 PID。
     * 每项先乘以 Q8 增益，最后右移 8 位，相当于除以 256。
     */
    /* 举例：kp_q8=180 表示比例系数 180/256，误差为 100 时比例项约为 70。
     * i_sum 累计每拍误差，d_error 是本拍与上一拍的差，改变控制周期会改变这两项的实际作用。 */
    integral_term = (int32_t)p->ki_q8 * p->i_sum;  /* 计算并保存integral_term。 */
    output_q8 = (int32_t)p->kp_q8 * e  /* 计算并保存尚未缩放的控制量。 */
              + integral_term
              + (int32_t)p->kd_q8 * d_error;  /* 加上微分系数与相邻两拍误差差值的乘积，结果仍为Q8。 */
    /* 正向手算：从零跳到+100，默认系数给出20800，右移得到81，下一步限到80。 */
    output = output_q8 >> 8;  /* 设置输出，取值为右移折算到输出量级。 */
    p->err_last = e;  /* 设置上一拍偏差，取值为e。 */

    /* 5. 输出限幅：steer 不允许超过左右轮速度单位范围。 */
    output = pid_clamp32(output, -p->out_max, p->out_max);  /* 把结果限制在允许范围内，写入输出。 */

    /*
     * 6. 一阶低通滤波。
     * filter=256 时完全使用本次输出；224 表示保留少量上次输出，动作更平滑。
     */
    filter = p->out_filter_q8;  /* 设置新输出权重，取值为p->out_filter_q8。 */
    if (filter > 256u) filter = 256u;  /* 新输出权重超过256u时，设置新输出权重，取值为256u。 */
    output = ((int32_t)filter * output
            + (256 - (int32_t)filter) * p->output_last) >> 8;  /* 右移折算到输出量级，写入输出。 */
    output = pid_clamp32(output, -p->out_max, p->out_max);  /* 把结果限制在允许范围内，写入输出。 */
    /* 同一示例第一拍滤波得到70，保存70用于下一拍；不要把滤波前的80写回来。 */
    p->output_last = output;  /* 设置上一拍滤波输出，取值为输出。 */

    return (int16_t)output;  /* 按接口类型返回输出。 */
}
