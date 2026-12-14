/* 运行真实扫掠状态机，只替代定时器的PWM输出。 */
#include <assert.h>
#include "../User/ultrasonic.c"

void TIM_SetCompare1(TIM_TypeDef *timer, uint16_t pulse)
{
    (void)timer;
    (void)pulse;
}

static int16_t sweep(int16_t front, int16_t side, int16_t endpoint)
{
    uint32_t tick;
    int16_t distance;
    uint8_t deg;
    servo_sweep_stop(0);
    servo_sweep_begin(0);
    for (tick=1; tick<150; tick++) {
        uint8_t angle=servo_get_angle();
        int16_t echo=angle==SERVO_SWEEP_LOW_DEG ? endpoint :
            angle<=SERVO_SWEEP_LOW_DEG+SERVO_SWEEP_STEP_DEG ? side : front;
        servo_sweep_step(tick,echo);
        if (servo_sweep_take_cycle(&distance,&deg)) return distance;
    }
    assert(0);
    return -1;
}

int main(void)
{
    assert(sweep(15,90,85)==85);  /* 正前近障不能算成侧向障碍。 */
    assert(sweep(90,0,0)==0);
    assert(sweep(90,90,-1)==0);   /* 一个侧角超时，另一个远距不足以放行。 */
    assert(sweep(90,20,-1)==20);
    assert(sweep(5,85,90)==85 && servo_sweep_front_blocked());
    return 0;
}
