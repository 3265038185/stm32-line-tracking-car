/* 闭环弯道试验：五路、四路读数都由模拟车身姿态产生。
 * 进入前沿直线，经过指定半径的四分之一圆弧后，再走500 mm直线。 */
#define LAP_REPLAY
#include "track_replay.c"

static double radius, half;
static int circle;  /* 非零时测连续绕圆，正号为下环，负号为交叉小圈。 */
static int second;  /* +1 连续同向弯，-1 连续反向弯，0 仅一个弯。 */
static double link_mm;  /* 两个四分之一圆之间的直线长度。 */
static double path_error(double x, double y)
{
    if (circle) return fabs(hypot(x,y-radius)-radius);
    if (second && y >= radius + link_mm) {
        /* 以第二个弯的起点为坐标原点。把两个转向镜像到同一侧后再计算半径误差。 */
        double u = (x-radius)*second + radius;
        double v = y-radius-link_mm;
        return u < 0 ? fabs(v-radius) : fabs(hypot(u,v)-radius);
    }
    if (y > radius) return fabs(x-radius);
    if (x < 0) return fabs(y);
    return fabs(hypot(x,y-radius)-radius);
}

static int on_stripe(double x, double y)
{
    return path_error(x,y) <= half;
}

int main(int argc, char **argv)
{
    double x=-850, y=0, yaw=0, vl=0, vr=0, pl=0, pr=0, peak=0;
    if (argc < 6) return 2;  /* 至少提供增益、滞后、左右方向、半径、半线宽。 */
    double gain=atof(argv[1]), lag=atof(argv[2]), h=CONTROL_PERIOD_MS/1000.0;
    int sign=atoi(argv[3]), tick, lost=0, blanks=0, period=10;
    double bias=0;  /* 以标定时的均值为基准，转弯时让一侧偏快、另一侧偏慢。 */
    int drop=0;  /* 0 不丢帧。正数表示每隔多少拍模拟一次前排全白。 */
    radius=atof(argv[4]); half=atof(argv[5]); /* 所有几何量按毫米计算。 */
    if (gain <= 0 || lag < 0 || abs(sign)!=1 || radius<=0 || half<=0) return 2;
    circle = argc>6 && !strcmp(argv[6],"circle");
    if (circle && argc>=9) {
        bias=atof(argv[7]);
        drop=atoi(argv[8]);
        if (fabs(bias)>=1.0 || drop<0) return 2;
    }
    if (argc>6 && (!strcmp(argv[6],"S") || !strcmp(argv[6],"U"))) {
        if (argc<8 || atof(argv[7])<0) return 2;
        second = !strcmp(argv[6],"U") ? 1 : -1;
        link_mm = atof(argv[7]);
        x = -450;  /* 前排只剩330 mm的直道，不能依靠长直道稳定姿态。 */
    }
    pid_init(&g_car.pid); track_init(&g_car.track); avoid_init(&g_car.avoid);
    if (circle) {
        x=-110;  /* 前排距底盘中心120 mm，此时前排已经越过切点10 mm。 */
        for(tick=0;tick<200;tick++) {
            pl+=wheel[0]*h*gain*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
            pr+=wheel[1]*h*gain*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
            if(tick%period==0) {
                s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_RL]=(int32_t)pl;
                s_encoder_total[AT8236_CH_FR]=s_encoder_total[AT8236_CH_RR]=(int32_t)pr;
                total_frame++;
            }
            run(4,6,1);
        }
        assert(g_car.pace.gain_milli);
        /* 依次给出下十字、第一分叉和真正入口，再交给运动学模型。 */
        run(31,15,6); run(4,6,98); run(5,6,6); run(4,6,20);
        run(5,6,5); assert(stage()==4);
        if(sign<0) {  /* 测左上小圈时，先走过下环两个出口证据和X入口。 */
            run(4,6,360);
            run(5,0,4); advance_mm(SENSOR_ROW_GAP_MM/2u+1u); run(4,6,20);run(5,0,4);
            assert(stage()==5);
            run(4,6,85); advance_mm(160); run(4,6,10);short_x(28,7);run(4,6,2);
            assert(stage()==6);
            pl=s_encoder_total[AT8236_CH_FL];pr=s_encoder_total[AT8236_CH_FR];
        }
        vl=wheel[0]*gain; vr=wheel[1]*gain;
    }
    /* 低速底盘模拟整圈可能超过一分钟。只给主机运动模型留足运行时间，
     * 车上的转弯、丢线、无运动和近障保护始终按原计时和轮程执行。 */
    for (tick=0;tick<(circle?8500:5400);tick++) {
        int f=0,m=0,i;
        double delta,d,err;
        vl += h/(lag+h)*((1.0+bias)*gain*wheel[0]-vl);  /* 用同样的一阶延迟表示两侧电机。 */
        vr += h/(lag+h)*((1.0-bias)*gain*wheel[1]-vr);
        d=(vl+vr)*h/2; delta=(vr-vl)*h/AVOID_TRACK_MM;
        x += d*cos(yaw+delta/2); y += d*sin(yaw+delta/2); yaw+=delta;
        pl+=vl*h*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        pr+=vr*h*ENCODER_COUNTS_PER_WHEEL_REV/WHEEL_CIRCUMFERENCE_MM_Q;
        if (tick%period==0) {
            s_encoder_total[AT8236_CH_FL]=s_encoder_total[AT8236_CH_RL]=(int32_t)pl;
            s_encoder_total[AT8236_CH_FR]=s_encoder_total[AT8236_CH_RR]=(int32_t)pr;
            total_frame++;
        }
        for (i=0;i<5;i++) {
            double off=(2-i)*15;
            if (on_stripe(x+120*cos(yaw)-off*sin(yaw),sign*(y+120*sin(yaw)+off*cos(yaw)))) f|=1<<i;
        }
        for (i=0;i<4;i++) {
            double off=(1.5-i)*15;
            if (on_stripe(x-off*sin(yaw),sign*(y+off*cos(yaw)))) m|=1<<i;
        }
        if (drop && tick%drop==drop/2) f=0;  /* 只遮蔽前排，保持中排真实的几何读数。 */
        run(f,m,1);
        if (!f) { blanks++; if (blanks>lost) lost=blanks; } else blanks=0;
        err=path_error(x,sign*y);
        if (err>peak) peak=err;
        if (argc>(second ? 8 : (circle && argc>=9 ? 9 : 7)) && tick%10==0)
            printf("%4d x=%.1f y=%.1f yaw=%.2f f=%d m=%d L%d R%d\n",tick,x,y,yaw,f,m,wheel[0],wheel[1]);
        if (message || err>140) break;
        if (second) {
            if (sign*y>radius+link_mm && second*(radius-x)>radius+250) break;
        } else if (circle ? sign*yaw>6.28 : sign*y > radius+500) break;
    }
    printf("gain=%.2f lag=%.2f sign=%d r=%.0f h=%.0f t=%.2f pk=%.1f x=%.1f y=%.1f yaw=%.2f gap=%d %s\n",
        gain,lag,sign,radius,half,tick*h,peak,x,y,yaw,lost,message?message:"-");
    if (second)
        return message || second*(radius-x)<=radius+250 || fabs(sign*y-2*radius-link_mm)>25 ||
            -second*cos(yaw)<.95 || peak>75;
    if (circle)
        return message || sign*yaw<=6.28 || peak>80 || x>80 || fabs(y)>100 || (sign>0 ? stage()!=4 : stage()!=7);
    return message || sign*y<=radius+500 || fabs(x-radius)>25 || sign*sin(yaw)<.95 || peak>75;
}
