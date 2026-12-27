/* 低速固件单元测试。以10 ms为一个控制拍，不需要连接电机。
 * 覆盖短赛道的频繁切换、失去反馈、低速避障和无延迟停车。 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../User/pace.h"
#include "../User/car_config.h"

/* 两轮可分别反接编码器。累计值跨过32位边界后，也应正确识别前进方向。 */
static void calibration(unsigned invert_left, unsigned invert_right)
{
    pace_t p = {0};
    uint32_t fl=0xffffff80u, fr=100u;
    unsigned t;
    int previous=0;
    for (t=0; t<160; ++t) {
        if (t%10==0) {
            uint32_t counts=(uint32_t)(p.left*0.032*ENCODER_COUNTS_PER_WHEEL_REV/
                                       WHEEL_CIRCUMFERENCE_MM_Q+0.5);
            fl+=invert_left ? 0u-counts : counts;
            fr+=invert_right ? 0u-counts : counts;
        }
        pace_sample(&p,t,t/10+1,fl,fr);
        pace_drive(&p,t,PACE_STRAIGHT,ROAD_CRUISE_COMMAND,ROAD_CRUISE_COMMAND);
        assert(p.left==p.right && p.left>0);
        assert(p.left<=(int)(p.gain_milli ? PACE_MEAN_COMMAND : PACE_LEARN_COMMAND));
        assert(p.left-previous<=(int)PACE_CRUISE_STEP && p.scale_q8<=256);
        previous=p.left;
    }
    assert(p.gain_milli>=310 && p.gain_milli<=330);
    assert(p.forward_l==(invert_left?-1:1) && p.forward_r==(invert_right?-1:1));
    assert(p.left>=(int)PACE_MEAN_COMMAND-2);

    /* 停转、恢复、跳变、长时间没收到回包，都不能突然变回更大的轮令。 */
    {
        pace_t stalled=p;
        pace_sample(&stalled,t,p.frame+1,fl,fr+120);
        pace_drive(&stalled,t,PACE_STRAIGHT,ROAD_CRUISE_COMMAND,ROAD_CRUISE_COMMAND);
        assert(!stalled.valid_motion && stalled.left==previous);
    }
    for (;t<188;++t) {
        pace_sample(&p,t,p.frame,fl,fr);
        pace_drive(&p,t,PACE_STRAIGHT,ROAD_CRUISE_COMMAND,ROAD_CRUISE_COMMAND);
        assert(p.left==previous && p.right==previous);
    }
    assert(!p.valid_motion && p.stale_events==1);
    pace_sample(&p,t,p.frame+1,fl+20000u,fr+20000u);
    pace_drive(&p,t,PACE_STRAIGHT,ROAD_CRUISE_COMMAND,ROAD_CRUISE_COMMAND);
    assert(!p.valid_motion && p.left==previous);
    pace_drive(&p,++t,PACE_STANDARD,0,0);
    assert(!p.left && !p.right);
}

/* 速度标定恰在两探头之间完成，不应一边漏线一边提速，也不应每拍丢一格。 */
static void launch_gap(void)
{
    pace_t p={0};
    unsigned t;
    p.left=p.right=159;
    p.gain_milli=320;
    for (t=0;t<20;++t) {
        p.launch_gap=1;
        pace_drive(&p,t,PACE_GAP,285,285);
        assert(p.left==159 && p.right==159 && !p.launch_gap && !p.steady);
    }
    pace_drive(&p,t++,PACE_STRAIGHT,285,285);  /* 再次见线才允许继续按斜坡提速。 */
    assert(p.left>159 && p.left<=159+(int)PACE_CRUISE_STEP);
    p.launch_gap=1;
    pace_drive(&p,t++,PACE_GAP,100,100);  /* 寻线主动收速立即生效。 */
    assert(p.left==100 && p.right==100);
    p.launch_line=1;
    pace_drive(&p,t,PACE_STANDARD,0,0);
    assert(!p.left && !p.right && !p.launch_line && !p.steady);
}

static void mode_changes(void)
{
    pace_t p={0};
    unsigned t;
    int before;
    p.valid_motion=1;
    p.gain_milli=320;
    for (t=0;t<120;++t) {
        before=p.left;
        pace_drive(&p,t,PACE_STRAIGHT,285,285);
        assert(p.left-before<=(int)PACE_CRUISE_STEP && p.left==p.right);
    }
    before=p.left;
    /* 直道、内侧轻偏、短空白、回中。输入相同的前进量，不能因为模式切换而变速。 */
    for (;t<420;++t) {
        int diff=t%3==1 ? 30 : 0;
        pace_mode_t mode=t%3==0 ? PACE_STRAIGHT : t%3==1 ? PACE_FOLLOW : PACE_GAP;
        pace_drive(&p,t,mode,285-diff,285+diff);
        assert(abs(p.left+p.right-2*before)<=2 && p.scale_q8<=256);
        if (diff) assert(p.right>p.left);
    }
    /* 直道标定成快底盘时也只逐步收油。已经在慢速巡航时改道不能突然冲刺。 */
    p.gain_milli=1000;
    for (;t<460;++t) {
        before=p.left;
        pace_drive(&p,t,PACE_STRAIGHT,285,285);
        assert(p.left<=before && before-p.left<=(int)PACE_STEP_COMMAND+2);
    }
    assert(p.left<=(int)PACE_ROAD_MM_S && p.left>=(int)PACE_ROAD_MM_S-2);
    for (;t<470;++t) {
        p.road_limit=PACE_ENTRY_MM_S;
        pace_drive(&p,t,PACE_FOLLOW,285,285);
    }
    assert(p.left<=(int)PACE_ENTRY_MM_S && p.left>=(int)PACE_ENTRY_MM_S-2);
    pace_drive(&p,t++,PACE_FOLLOW,-160,320);
    assert(p.left<0 && p.right>0 && abs(2*p.left+p.right)<=1);
    pace_drive(&p,t,PACE_FOLLOW,0,0);
    assert(!p.left && !p.right);
}

static void avoidance(void)
{
    pace_t p={0};
    unsigned t;
    int before;
    p.gain_milli=320;
    p.valid_motion=1;
    for (t=0;t<100;++t) pace_drive(&p,t,PACE_STRAIGHT,285,285);
    /* 即使慢车低于毫米限速，接近复核区时仍要平稳接近确认轮令。 */
    for (t=PACE_APPROACH_CM+10u; t>=OBSTACLE_STOP_CM; --t) {
        before=p.left;
        p.approach_cm=(uint8_t)t;
        pace_drive(&p,150-t,PACE_FOLLOW,285,285);
        assert(p.left<=before && before-p.left<=11 && p.left==p.right);
        assert(!p.approach_cm);
    }
    assert(p.left<=AVOID_CONFIRM_SPEED && p.left>=AVOID_CONFIRM_SPEED-2);
    pace_drive(&p,150,PACE_STANDARD,0,0);
    p.sample_tick=151;
    for (t=151;t<170;++t) {
        before=p.right;
        pace_drive(&p,t,PACE_AVOID,-105,105);
        assert(p.left==-p.right && p.right>0);
        assert(p.right-before<=(int)PACE_AVOID_STEP);
        assert(p.scale_q8<=PACE_AVOID_MAX_Q8);
    }
    assert(p.right>105);   /* 低速转向仍有克服静摩擦的余量。 */
    pace_drive(&p,180,PACE_AVOID,-105,105);
    assert(p.left==-105 && p.right==105); /* 缺帧不可一直额外助力。 */
    pace_drive(&p,181,PACE_AVOID,0,0);
    assert(!p.left && !p.right);
}

/* 连续变向时以两侧最终轮令为准。同一序列左右镜像，结果也必须镜像。
 * 每对目标的和都是301，故意用奇数，防止由整数除法引入反复跳动。 */
static void steering(void)
{
    static const int goals[][2] = {{110,191},{25,276},{-40,341},{184,117},{150,151}};
    pace_t a={0}, b={0};
    unsigned k,t;
    a.left=b.right=150;
    a.right=b.left=151;
    for (k=0; k<sizeof(goals)/sizeof(goals[0]); ++k) {
        int left=goals[k][0], right=goals[k][1];
        for (t=0;t<65;++t) {
            int previous=a.right-a.left;
            int goal=right-left;
            unsigned step=k==0 ? STEER_TRIM_STEP : k==1 ? STEER_ARC_STEP : STEER_EDGE_STEP;
            pace_mode_t mode=t==4 ? PACE_GAP : PACE_FOLLOW;
            a.steer_step=b.steer_step=(uint8_t)step;
            pace_drive(&a,t,mode,left,right);
            pace_drive(&b,t,mode,right,left);
            assert(a.left+a.right==301 && a.left==b.right && a.right==b.left);
            assert(!a.steer_step && !b.steer_step);  /* 不把这拍的限制留给其他状态。 */
            assert(abs(a.right-a.left-previous)<=(int)(2*step));
            assert(abs(goal-a.right+a.left)<=abs(goal-previous));  /* 逼近目标，不反向走。 */
        }
        assert(a.left==left && a.right==right);  /* 稳态仍可反转内轮通过急弯。 */
    }
    /* 均速突然下调时，不能为了延续上一拍的强转而反转内轮。 */
    a.left=12; a.right=288; a.steer_step=STEER_TRIM_STEP;
    pace_drive(&a,65,PACE_FOLLOW,40,40);
    assert(a.left>0 && a.right>0 && a.left+a.right==80);
    a.steer_step=STEER_TRIM_STEP;
    pace_drive(&a,66,PACE_STANDARD,0,0);
    assert(!a.left && !a.right && !a.steer_step);  /* 急停没有斜坡。 */
    for (t=0;t<16;++t) {
        int before=a.right;
        pace_drive(&a,t,PACE_AVOID,-AVOID_PIVOT_SPEED,AVOID_PIVOT_SPEED);
        assert(a.left==-a.right && a.right>=before && a.right-before<=(int)PACE_PIVOT_STEP);
    }
    assert(a.right==AVOID_PIVOT_SPEED);
    pace_drive(&a,17,PACE_AVOID,0,0);
    assert(!a.left && !a.right);
}

static void geometry(void)
{
    pace_t p={0};
    int16_t l,r;
    int old;
    unsigned side, t;
    for (side=0;side<2;side++) {
        /* 不清空p。先模拟左二8拍，再模拟右二8拍，两次都应保留均速。 */
        l=r=285;
        for (t=0;t<8;t++) {
            pace_bend(&p,side?8u:2u,0,l,r,&l,&r);
            assert(l+r==570 && (side ? l>r : r>l)); /* 轻微偏航只调差速。 */
        }
    }
    /* 直角弯左右镜像。持续压到最外路后，内轮能下探到 22，外轮继续推。 */
    for (side=0;side<2;side++) {
        l=r=160;
        for (t=0;t<12;t++) pace_bend(&p,side?16u:1u,0,l,r,&l,&r);
        assert((side?r:l)==ROAD_INNER_MIN && (side?l:r)==320-ROAD_INNER_MIN);
        l=r=285;
        for (t=0;t<20;t++) pace_bend(&p,side?8u:2u,0,l,r,&l,&r);
        assert((side?l-r:r-l)==180);
    }
    l=r=RING_CRUISE_SPEED;
    for (t=0;t<8;t++) pace_bend(&p,4,1,l,r,&l,&r);
    assert(l+r==2*RING_CRUISE_SPEED && r>l);
    /* 轮距乘以两轮平均速度除以完整差速，得到车身转弯半径。 */
    assert(abs(RING_CRUISE_SPEED*(int)AVOID_TRACK_MM/(r-l)-298)<6);
    old=r;
    pace_bend(&p,2,1,l,r,&l,&r);
    assert(l+r==2*RING_CRUISE_SPEED && r>old && r<=old+14);
    old=r;
    pace_bend(&p,1,1,l,r,&l,&r);
    assert(r-old==24);   /* 最外侧见线仍能快速纠偏。 */
    for (t=0;t<8;t++) pace_bend(&p,8,1,l,r,&l,&r);
    assert(l+r==2*RING_CRUISE_SPEED && r>l && r-l<60); /* 右二短时串线，保留一部分弧度。 */
    pace_bend(&p,4,1,-142,222,&l,&r);
    assert(l+r<=80+2*(int)PACE_STEP_COMMAND); /* 内轮仍在反转时，均速不跳到满速。 */
    p.gain_milli=320;
    for (t=0;t<100;++t) pace_drive(&p,t,PACE_FOLLOW,97,163);
    assert(p.left==97 && p.right==163); /* 环岛不再按速度系数放大轮令。 */
    for (;t<150;++t) pace_drive(&p,t,PACE_FOLLOW,228,228);
    for (old=0;old<=SMALL_LOOP_INNER_DIFF;old+=SMALL_LOOP_FINE_STEP) {
        int before=p.left+p.right;
        pace_drive(&p,t++,PACE_FOLLOW,228+old,228-old);
        assert(abs(p.left+p.right-before)<=2 && p.right>0 && p.left<=DRIVER_COMMAND_LIMIT);
    }
}

/* 开始时 G 错估得很高。检查缓慢回到正常速度，及单轮堵转时不得照搬。 */
static void relearn(unsigned stuck)
{
    pace_t p = {0};
    unsigned i, count = 0;
    p.gain_milli = 1250;
    p.left = p.right = (int16_t)(PACE_ROAD_MM_S*1000u/p.gain_milli);
    for (i=0; i<650; ++i) {
        int before = p.left;
        if (i%10u == 0) {
            count += (unsigned)(p.left * .032 * ENCODER_COUNTS_PER_WHEEL_REV /
                                 WHEEL_CIRCUMFERENCE_MM_Q + .5);
            pace_sample(&p,i,i/10+1,count,stuck ? 0 : count);
        }
        pace_drive(&p,i,PACE_STRAIGHT,ROAD_CRUISE_COMMAND,ROAD_CRUISE_COMMAND);
        assert(p.left == p.right && p.left<=before+(int)PACE_CRUISE_STEP);
        if (i<70 || stuck) assert(p.gain_milli==1250);
    }
    if (!stuck) assert(p.gain_milli<420 && p.left>=(int)PACE_MEAN_COMMAND-2);
}

int main(void)
{
    pace_t p={0};
    unsigned i;
    for (i=0;i<4;++i) calibration(i&1u,i&2u);
    launch_gap();
    mode_changes();
    geometry();
    steering();
    avoidance();
    relearn(0);
    relearn(1);
    p.steady=1;
    pace_sample(&p,10,1,100,0u-100u);
    assert(!p.forward_l && !p.forward_r);
    pace_sample(&p,20,2,200,0u-200u);
    assert(!p.gain_milli && p.forward_l==1 && p.forward_r==-1);
    memset(&p,0,sizeof p);
    for (i=0;i<=130;i++) {
        pace_sample(&p,i,i/10+1,i/10*120u,i/10*30u);
        pace_drive(&p,i,PACE_STRAIGHT,285,285);
        assert(p.left<=(int)PACE_LEARN_COMMAND && !p.gain_milli);
    }
    memset(&p,0,sizeof p);
    pace_drive(&p,0xfffffff0u,PACE_STANDARD,0,0);
    assert(!pace_elapsed_ms(&p,1));
    pace_drive(&p,0xfffffffau,PACE_STRAIGHT,6,6);
    assert(60u==pace_elapsed_ms(&p,0));
    assert(60000u==pace_elapsed_ms(&p,5994u));
    assert(p.left && p.right);
    puts("PASS low speed, calibration, mode changes, cornering, approach, stale feedback and stop");
    return 0;
}
