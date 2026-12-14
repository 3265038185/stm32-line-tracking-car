/* 运行真实扫掠状态机，只替代定时器的PWM输出。 */
#include <assert.h>  /* 引入assert.h中的接口与类型。 */
#include "../User/ultrasonic.c"  /* 引入../User/ultrasonic.c中的接口与类型。 */

void TIM_SetCompare1(TIM_TypeDef *timer, uint16_t pulse)  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
{
    (void)timer;  /* 显式忽略该值，保留同一调用接口。 */
    (void)pulse;  /* 显式忽略该值，保留同一调用接口。 */
}

static int16_t sweep(int16_t front, int16_t side, int16_t endpoint)  /* 接口用途：调用 sweep。 */
{
    uint32_t tick;  /* 声明节拍编号。 */
    int16_t distance;  /* 声明距离。 */
    uint8_t deg;  /* 声明舵机角度。 */
    servo_sweep_stop(0);  /* 停止侧扫并让探头回正。 */
    servo_sweep_begin(0);  /* 启动右侧扫描。 */
    for (tick=1; tick<150; tick++) {  /* 按初值、继续条件和步进依次处理各项。 */
        uint8_t angle=servo_get_angle();  /* 计算并保存角度。 */
        int16_t echo=angle==SERVO_SWEEP_LOW_DEG ? endpoint :  /* 设置前方回波距离，取值为按条件选择两个候选值之一。 */
            angle<=SERVO_SWEEP_LOW_DEG+SERVO_SWEEP_STEP_DEG ? side : front;  /* 设置angle<，取值为按条件选择两个候选值之一。 */
        servo_sweep_step(tick,echo);  /* 处理当前回波并推进侧扫。 */
        if (servo_sweep_take_cycle(&distance,&deg)) return distance;  /* 按位检查指定信号，依据结果决定是否执行，返回距离。 */
    }
    assert(0);  /* 校验模拟结果，不满足条件时报告失败。 */
    return -1;  /* 返回表达式的计算结果。 */
}

int main(void)  /* 接口用途：运行固件主循环。 */
{
    assert(sweep(15,90,85)==85);  /* 正前近障不能算成侧向障碍。 */
    assert(sweep(90,0,0)==0);  /* 校验模拟结果，不满足条件时报告失败。 */
    assert(sweep(90,90,-1)==0);   /* 一个侧角超时，另一个远距不足以放行。 */
    assert(sweep(90,20,-1)==20);  /* 校验模拟结果，不满足条件时报告失败。 */
    assert(sweep(5,85,90)==85 && servo_sweep_front_blocked());  /* 校验模拟结果，不满足条件时报告失败。 */
    return 0;  /* 返回0。 */
}
