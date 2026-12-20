/* 主机端单元测试。输入假设每100 ms收到一帧累计脉冲，不连接电机。 */
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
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
/* 这些检查针对驱动板收到的指令变化，不把仿真的轮速换算系数当成实车测量值。 */
static void circle_continuity(void)
{
    pace_t p = {0};
    unsigned t = 0, i;
    int before, old, left, right;
    int16_t l, r;
    p.valid_motion = 1;
    p.gain_milli = 320;  /* 慢车容易让外轮达到驱动板上限。 */
    for (i=0; i<120; ++i)
        pace_drive(&p,t++,PACE_RING,97,163);
    assert(p.scale_q8>256 && p.right<=DRIVER_COMMAND_LIMIT);
    before = p.scale_q8;
    for (i=0; i<PACE_RING_GAP_MS/CONTROL_PERIOD_MS; ++i) {
        pace_drive(&p,t++,PACE_RING_GAP,97,163);
        assert(p.scale_q8==before);  /* 短暂走过相邻探头的间隙时不反复收油、提速。 */
    }
    pace_drive(&p,t++,PACE_RING_GAP,97,163);
    assert(p.scale_q8<before);  /* 长时间空白必须降速。 */
    before = p.scale_q8;
    pace_drive(&p,t++,PACE_GAP,97,163);
    assert(p.scale_q8<before);  /* 切回普通丢线时不可重新获得宽限期。 */
    pace_drive(&p,t++,PACE_STANDARD,0,0);
    assert(!p.left && !p.right);  /* 任何时候都能立即停轮。 */

    l=97; r=163;
    pace_bend(&p,2,1,l,r,&l,&r);
    assert(l+r==260 && r>163 && r<=177);  /* 内侧缓慢增大差速。 */
    old = r;
    pace_bend(&p,1,1,l,r,&l,&r);
    assert(r-old==24);  /* 外侧探头仍能迅速纠偏。 */
    for (i=0; i<120; ++i)
        pace_drive(&p,t++,PACE_SMALL_LOOP,228,228);
    before = p.left+p.right;
    for (i=0; i<=SMALL_LOOP_INNER_DIFF; i+=SMALL_LOOP_FINE_STEP) {
        left=p.left; right=p.right;
        pace_drive(&p,t++,PACE_SMALL_LOOP,228+i,228-i);
        assert(p.left<=DRIVER_COMMAND_LIMIT && p.right>0);
        assert(abs(p.left-left)<=50 && abs(p.right-right)<=50);
        assert(abs(p.left+p.right-before)<=2);  /* 细纠偏时两轮此增彼减，车身前进量近似不变。 */
    }
    /* 仿真里左二持续见黑后，轮令为157、273，进入 X 口时应逐拍回正。
     * 旧的外轮预算会把792骤降到651，这里检验斜入和镜像的单拍变化。 */
    for (i=0; i<2; ++i) {
        p.scale_q8=743;
        left=p.left=i ? 792 : 455;
        right=p.right=i ? 455 : 792;
        pace_drive(&p,t++,PACE_SMALL_LOOP,i ? 253 : 177,i ? 177 : 253);
        assert(abs(p.left-left)<=90 && abs(p.right-right)<=90);
        assert(abs(p.left-p.right)<abs(left-right));  /* 斜穿时差速应当收小。 */
    }
    p.valid_motion = 0;
    pace_drive(&p,t++,PACE_SMALL_LOOP,356,100);
    assert(p.left==356 && p.right==100);  /* 失去可信编码器反馈，立即撤回额外倍率。 */
}

/* 直穿第一个十字后逐步收速。遇到下一处分叉要服从新的硬上限。 */
static void pass_transition(void)
{
    pace_t p = {0};
    unsigned t;
    p.gain_milli=320; p.valid_motion=1;
    for (t=0; t<100; ++t) {
        p.road_limit=PACE_ROAD_MM_S;
        pace_drive(&p,t,PACE_STRAIGHT,285,285);
    }
    assert(p.left>630);
    for (; t<112; ++t) {
        int before=p.left;
        p.road_limit=PACE_FORK_MM_S;
        pace_drive(&p,t,PACE_PASS,285,285);
        assert(p.left==p.right && p.left<=before && before-p.left<=21);
    }
    assert(p.left*p.gain_milli<=PACE_FORK_MM_S*1000u);
    p.road_limit=PACE_ENTRY_MM_S;
    pace_drive(&p,t,PACE_PASS,285,285);
    assert(p.left*p.gain_milli<=PACE_ENTRY_MM_S*1000u);
}

/* 停止收到新帧时提前收回倍率。真正的停转或急停仍走单独的立即停车路径。 */
static void feedback_transition(void)
{
    pace_t p={0};
    uint32_t t;
    int previous;
    p.valid_motion=1; p.gain_milli=320; p.frame=1;
    for (t=0; t<100; ++t) {
        p.road_limit=PACE_ROAD_MM_S;
        pace_drive(&p,t,PACE_STRAIGHT,285,285);
    }
    assert(p.left>630);
    {
        pace_t gap=p;
        unsigned i;
        for (i=0; i<PACE_GAP_BRIDGE_MS/CONTROL_PERIOD_MS; ++i) {
            gap.road_limit=PACE_ROAD_MM_S;
            pace_drive(&gap,t+i,PACE_LINE_GAP,285,285);
            assert(gap.left==p.left && gap.right==p.right);  /* 只维持，不继续提速。 */
        }
        pace_drive(&gap,t+i,PACE_GAP,285,285);
        assert(gap.left<p.left && gap.right<p.right);  /* 换模式也不能重新获得宽限。 */
    }
    p.sample_tick=100;
    for (t=101; t<=125; ++t) {
        previous=p.left;
        pace_sample(&p,t,1,0,0);  /* 持续读到同一帧，不应每拍都刷新时间。 */
        p.road_limit=PACE_ROAD_MM_S;
        pace_drive(&p,t,PACE_STRAIGHT,285,285);
        assert(previous>=p.left && previous-p.left<=55 && p.left==p.right);
    }
    assert(!p.valid_motion && p.left==285 && p.stale_events==1);
    pace_drive(&p,t++,PACE_STANDARD,0,0);
    pace_drive(&p,t++,PACE_AVOID,-105,105);
    assert(p.left==-p.right && p.right>0 && p.right<=38);  /* 未恢复反馈也不能猛起步。 */
    pace_drive(&p,t++,PACE_AVOID,0,0);
    assert(!p.left && !p.right);

    /* 短直线不够标定车速，但两帧同方向的数据已能分辨左右轮前进时的计数方向。 */
    memset(&p,0,sizeof p);
    p.steady=1;
    pace_sample(&p,10,1,100,0u-100u);
    assert(!p.forward_l && !p.forward_r);
    pace_sample(&p,20,2,200,0u-200u);
    assert(!p.gain_milli && p.forward_l==1 && p.forward_r==-1);
}

int main(void)
{
    pace_t p = {0};
    unsigned i;
    feedback_transition();
    short_straight();
    pass_transition();
    circle_continuity();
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
    puts("PASS speed calibration, circle transitions, bounds, stale feedback, wrap and emergency stop");
    return 0;
}
