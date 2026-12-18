/* 主机端单元测试。输入假设每100 ms收到一帧累计脉冲，不连接电机。 */
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "../User/pace.h"
#include "../User/car_config.h"

static void calibration(int invert_left, int invert_right)
{
    pace_t p = {0};
    unsigned n;
    uint32_t left = 0xffffff80u, right = 100u; /* 故意让计数器越过无符号边界。 */
    int16_t previous = 0;
    for (n=0;n<90;n++) {
        if (n%10==0) {
            uint32_t counts = (uint32_t)(p.left*0.032*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q+0.5);
            left += invert_left ? 0u-counts : counts;
            right += invert_right ? 0u-counts : counts;
        }
        pace_sample(&p,n,n/10+1,left,right);
        pace_drive(&p,n,PACE_STRAIGHT,285,285);
        assert(p.left==p.right && p.left>=PACE_LEARN_COMMAND-1 && p.left<=DRIVER_COMMAND_LIMIT);
        if (!p.gain_milli && p.valid_motion) assert(p.left<=PACE_LEARN_COMMAND);
        if (previous) assert(p.left-previous<=(int)((285*PACE_RISE_Q8+255u)/256u));  /* 恒定直道只允许斜坡加速。 */
        previous=p.left;
    }
    assert(p.gain_milli>=310 && p.gain_milli<=330);  /* 轮速系数应接近假设的0.32。 */
    assert(p.forward_l==(invert_left?-1:1) && p.forward_r==(invert_right?-1:1));
    assert(p.left>2*285);
    {
        pace_t single = p;  /* 一侧轮子不再报告位移，不能继续保持高倍率。 */
        pace_sample(&single,90,p.frame+1,left,right+120u);
        pace_drive(&single,90,PACE_STRAIGHT,285,285);
        assert(!single.valid_motion && single.left==285 && single.right==285);
    }
    pace_drive(&p,n++,PACE_RING,120,240);
    assert(p.left>120 && p.right>=2*p.left && p.right<=2*p.left+1);
    pace_drive(&p,n++,PACE_BEND,-160,320);
    assert(p.left<0 && p.right>0 && p.right+2*p.left<=1 && p.right<=DRIVER_COMMAND_LIMIT);
    pace_drive(&p,n++,PACE_STANDARD,0,0);
    assert(p.left==0 && p.right==0);  /* 刹车不等待降速斜坡。 */
    pace_sample(&p,140,p.frame,left,right);
    pace_drive(&p,140,PACE_STRAIGHT,285,285);
    assert(!p.valid_motion && p.left==285 && p.right==285); /* 一直重复旧帧不能当成新反馈。 */
    pace_sample(&p,150,p.frame+1,left+20000u,right+20000u);
    pace_drive(&p,150,PACE_STRAIGHT,285,285);
    assert(!p.valid_motion && p.left==285);
}
/* 即使基础轮令突然从弯道变为旧版直道的370，也只允许车身逐拍加速。 */
static void short_straight(void)
{
    pace_t p = {0};
    int previous, index;
    p.valid_motion=1;
    p.gain_milli=320;
    p.left=80; p.right=220;
    for (index=0;index<100;index++) {
        previous=p.left+p.right;
        pace_drive(&p,index,PACE_CONNECTOR,370,370);
        assert(p.left==p.right);
        assert((p.left+p.right-previous)*p.gain_milli <= 2000*PACE_RISE_MM_S);
        assert(p.left*p.gain_milli<=1000*PACE_CRUISE_MM_S);
    }
    assert(p.left>700);  /* 限制加速不能让轮令卡在最初的低速。 */
    pace_drive(&p,101,PACE_BEND,90,270);
    assert(p.right>=3*p.left && p.right<=3*p.left+2);  /* 相同系数不改变左右比例。 */
    pace_drive(&p,102,PACE_STANDARD,0,0);
    assert(!p.left && !p.right);  /* 任意一拍都能立即停。 */
    p.gain_milli=1100; p.valid_motion=0;  /* 已知快车掉帧，不能因回到倍率1而超过上限。 */
    pace_drive(&p,103,PACE_CONNECTOR,370,370);
    assert(p.left==p.right && p.left*1100<=1000*PACE_CRUISE_MM_S);
    previous=p.scale_q8; p.valid_motion=1;
    for (index=104; index<117; ++index) {
        pace_drive(&p,index,PACE_GAP,240,240);
        assert(p.scale_q8<=previous);  /* 探头落在缝隙时不抢油。 */
    }
}
int main(void)
{
    pace_t p = {0};
    unsigned i;
    short_straight();
    for (i=0; i<2; ++i) {
        pace_t test = {0};
        int16_t l=285, r=285;
        for (int tick=0; tick<8; ++tick) {
            pace_bend(&test,i ? 8u : 2u,0,l,r,&l,&r);
            assert(l+r==570 && (i ? l>r : r>l)); /* 小偏移保留前进量。 */
        }
    }
    for(i=0;i<4;i++) calibration(i&1,i&2);
    for(i=0;i<=100;i++) {
        pace_sample(&p,i,i/10+1,i/10*120u,i/10*30u);
        pace_drive(&p,i,PACE_STRAIGHT,285,285);
        assert(p.left<=285 && !p.gain_milli);  /* 两轮差距过大时不标定。 */
    }
    memset(&p,0,sizeof p);
    pace_drive(&p,0xfffffff0u,PACE_STANDARD,0,0);
    assert(!pace_elapsed_ms(&p,1));
    pace_drive(&p,0xfffffffau,PACE_STRAIGHT,6,6);
    assert(60u==pace_elapsed_ms(&p,0));
    assert(60000u==pace_elapsed_ms(&p,5994u));  /* 系统节拍回绕仍正确计时。 */
    assert(p.left && p.right); /* 计时达到一分钟不得伪造到达终点。 */
    puts("PASS speed calibration, bounds, stale feedback, wrap and emergency stop");
    return 0;
}
