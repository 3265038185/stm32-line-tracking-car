/**
 ******************************************************************************
 * @file    car_config.h
 * @brief   循迹避障小车 —— 集中配置头文件（唯一参数来源，禁止散落魔数）
 *
 * 硬件：STM32F103C8T6 + 4×霍尔编码器TT马达(松甲AT8236驱动板,串口闭环)
 *        + 四驱橡胶轮。
 * 所有引脚、有效电平、PWM频率、控制周期、PID参数、终点阈值、里程标定
 * 全部集中在此。
 *
 * 带"待实测/待标定"的常量须实测后填写。
 ******************************************************************************
 */
#ifndef __CAR_CONFIG_H  /* 未定义此宏时才编译下文。 */
#define __CAR_CONFIG_H  /* 标记本头文件已展开或启用该编译选项。 */

/* 阅读常量时先看单位：_MS 为毫秒，_MM 为毫米，_TICKS 为控制节拍。若每拍 10 ms，则 25 拍等于 250 ms。轮速目标 100 对应发给驱动板的 0.100。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

/* ============================= 系统 ============================= */
#define SYSCLK_HZ             72000000UL    /* 系统时钟 72MHz (HSE 8MHz ×9) */

/* ============================= 循迹传感器 ============================= */
#define SENSOR_PORT           GPIOA  /* 定义编译期常量或宏 SENSOR_PORT。 */
#define SENSOR1_PIN           GPIO_Pin_0     /* 逻辑最左：接模块 OUT5 */
#define SENSOR2_PIN           GPIO_Pin_1     /* 左中：接模块 OUT4 */
#define SENSOR3_PIN           GPIO_Pin_2     /* 逻辑中间：接模块 OUT3 */
#define SENSOR4_PIN           GPIO_Pin_3     /* 右中：接模块 OUT2 */
#define SENSOR5_PIN           GPIO_Pin_4     /* 逻辑最右：接模块 OUT1 */
#define SENSOR_PIN_ALL        (SENSOR1_PIN | SENSOR2_PIN | SENSOR3_PIN | \
                               SENSOR4_PIN | SENSOR5_PIN)  /* 定义编译期常量或宏 SENSOR_PIN_ALL。 */

/* 黑线有效电平：实测确认——白底 0.83V(低=0)，黑底 3.5V(高=1)。
 * 即"感应黑色时输出高电平"，与传感器手册一致。 */
#define SENSOR_BLACK_LEVEL    1u  /* 定义编译期常量或宏 SENSOR_BLACK_LEVEL。 */
#define MID_BLACK_LEVEL       0u  /* 四路模块独立极性：手册标注黑=0 */

/* 5 路权重（左→右），误差放大 100 倍 → 范围约 [-200, +200] */
#define SENSOR_ERROR_SCALE    100  /* 定义编译期常量或宏 SENSOR_ERROR_SCALE。 */
/* 选线连续性保护：前排名义误差突然跳变超过该值、且中排没有证据时，
 * 先保持上一拍线位若干拍，避免直接扑向旁边的平行干扰线。 */
#define SENSOR_JUMP_LIMIT     150  /* 定义编译期常量或宏 SENSOR_JUMP_LIMIT。 */
#define SENSOR_JUMP_HOLD_TICKS 2u   /* 只压2拍(20ms)毛刺；10拍会让急弯直走丢线 */

/* ============================= 四轮电机（松甲 AT8236 驱动板，串口） =============================
 * 以实际单通道测试结果为准：A=后右 RR，B=后左 RL，C=前右 FR，D=前左 FL。
 * 用 USART1 发文本命令（115200 8N1，$ 开头 ! 结尾）。
 * 板子自带闭环调速：发 $Car:left,right,0,0! 即可，编码器不用 STM32 读。 */
#define AT8236_USART          USART1  /* 定义编译期常量或宏 AT8236_USART。 */
#define AT8236_PORT           GPIOA  /* 定义编译期常量或宏 AT8236_PORT。 */
#define AT8236_TX_PIN         GPIO_Pin_9    /* PA9 = USART1_TX → 板子 RX */
#define AT8236_RX_PIN         GPIO_Pin_10   /* PA10 = USART1_RX → 板子 TX */
#define AT8236_BAUD           115200u  /* 定义编译期常量或宏 AT8236_BAUD。 */

/* AT8236 初始化参数（$MOTOR_PARAM:轮径cm,编码器环线数,减速比!） */
#define AT8236_MOTOR_TYPE     1u            /* 1 = TT 马达 */
#define AT8236_WRITE_CONFIG_ON_BOOT 0       /* 0=保持板端配置；仅完成实测标定后才允许写入 */
#define AT8236_BOOT_STOP_REPEATS 20u        /* 启动阶段每约100ms重复停车，共约2秒 */
#define AT8236_ENCODER_POLARITY 1u          /* 仅开启配置写入时生效；尚未实测确认 */
#define AT8236_WHEEL_DIAM_CM  6u            /* 轮径 cm，待实测 */
#define AT8236_ENCODER_LINES  13u           /* 13 线霍尔编码器 */
#define AT8236_GEAR_RATIO     48u           /* 减速比 1:48 */
/* 四轮通道映射：0=A,1=B,2=C,3=D。按实际接线改这里！
 * 四个电机均为霍尔编码器马达，统一走 $Car 闭环。 */
#define AT8236_CH_FL          3             /* 前左 → 通道 D */
#define AT8236_CH_FR          2             /* 前右 → 通道 C */
#define AT8236_CH_RL          1             /* 后左 → 通道 B */
#define AT8236_CH_RR          0             /* 后右 → 通道 A */

/* ============================= 声光提示 ============================= */
#define LED_PORT              GPIOC  /* 定义编译期常量或宏 LED_PORT。 */
#define LED_PIN               GPIO_Pin_13    /* PC13：仅驱动指示灯，不能带大电流负载 */

/* ============================= HC-SR04 超声波 ============================= */
#define TRIG_PORT             GPIOA  /* 定义编译期常量或宏 TRIG_PORT。 */
#define TRIG_PIN              GPIO_Pin_5     /* PA5：HC-SR04 Trig */
#define ECHO_PORT             GPIOC  /* 定义编译期常量或宏 ECHO_PORT。 */
#define ECHO_PIN              GPIO_Pin_14    /* PC14（非 5V 容忍，Echo 需分压） */
#define ECHO_EXTI_LINE        EXTI_Line14  /* 定义编译期常量或宏 ECHO_EXTI_LINE。 */
#define ECHO_EXTI_PORT_SRC    GPIO_PortSourceGPIOC  /* 定义编译期常量或宏 ECHO_EXTI_PORT_SRC。 */
#define ECHO_EXTI_PIN_SRC     GPIO_PinSource14  /* 定义编译期常量或宏 ECHO_EXTI_PIN_SRC。 */
#define ECHO_EXTI_IRQn        EXTI15_10_IRQn  /* 定义编译期常量或宏 ECHO_EXTI_IRQn。 */
#define ULTRASONIC_TIM        TIM2           /* 微秒计时 (1MHz) */
#define ULTRASONIC_RCC        RCC_APB1Periph_TIM2  /* 定义编译期常量或宏 ULTRASONIC_RCC。 */

/* ============================= SG90 舵机（HC-SR04 云台） =============================
 * 信号线接 PA6（TIM3_CH1），50 Hz PWM，0.5~2.5 ms 对应 0~180°。
 * 舵机电源必须用独立 5 V，和 STM32 共地；不要用 3.3 V 或板载小电流 5 V。 */
#define SERVO_ENABLE          1u    /* 0=不初始化 PA6，保留舵机不动作 */
#define SERVO_TIM             TIM3  /* 定义编译期常量或宏 SERVO_TIM。 */
#define SERVO_RCC             RCC_APB1Periph_TIM3  /* 定义编译期常量或宏 SERVO_RCC。 */
#define SERVO_PORT            GPIOA  /* 定义编译期常量或宏 SERVO_PORT。 */
#define SERVO_PIN             GPIO_Pin_6    /* TIM3_CH1，默认复用，无需重映射 */
#define SERVO_PULSE_MIN_US    500u          /* 0° */
#define SERVO_PULSE_MAX_US    2500u         /* 180° */
#define SERVO_PERIOD_US       20000u        /* 50 Hz */
#define SERVO_FRONT_DEG       105u           /* 当前安装：105°正前，角度减小向右 */
#define SERVO_SCAN_START_DEG  0u            /* 当前从正右开始；改成 180 则从正左开始 */
#define SERVO_SCAN_END_DEG    180u          /* 扫到正左；START>END 时程序自动反向扫描 */
#define SERVO_SCAN_STEP_DEG   30u           /* 每步角度，越小越细但越慢 */
#define SERVO_SETTLE_MS       300u          /* 每步等到舵机稳定 */
#define SERVO_MEASURE_MS      250u          /* 每个角度等待新的超声波结果 */
#define SERVO_SCAN_ON_START   0u            /* 0=上电不自动扫，立即起步；需要时手动 SCAN */
#define SERVO_MIRROR          0u            /* 1=方向相反（脉冲映射翻转） */

/* 行驶中周期性右扫（右侧雷达）。只在正常直线、前方空旷时启动；
 * 扫描期间前方距离不参与避障，扫描结束回到 SERVO_FRONT_DEG 再恢复。 */
#define SERVO_RADAR_ENABLE      0u    /* 关闭行驶中的周期右扫 */
#define SERVO_RADAR_PERIOD_MS   3000u  /* 每隔多久向右看一次 */
#define SERVO_RADAR_ANGLE_DEG   (SERVO_FRONT_DEG - 80u)    /* 正前向右80°，预留机械端点余量 */
#define SERVO_RADAR_SETTLE_MS   150u   /* 转到右侧后等稳定 */
#define SERVO_RADAR_MEASURE_MS  150u   /* 右侧测距最长等待 */
#define SERVO_RADAR_MIN_CLEAR_CM 40u   /* 前方至少这么远才开始右看，避免盲区影响避障 */

/* 绕障时的右侧观望：只在平行/越障段把舵机转向右侧，
 * 进入下一段自动回正。关闭周期雷达后，正常循迹始终正前。 */
#define SERVO_AVOID_LOOK_ENABLE 1u  /* 定义编译期常量或宏 SERVO_AVOID_LOOK_ENABLE。 */
#define SERVO_AVOID_LOOK_DEG    (SERVO_FRONT_DEG - 80u)    /* 正前向右80°，预留机械端点余量 */
#define SERVO_MOVE_SETTLE_MS    200u   /* 手动/避障切角后的正前测距屏蔽时间 */
/* 上电自检：初始化时把舵机 正前 → 右侧 → 正前 各停约 0.4 s。
 * 目的是不看代码也能判断舵机本体、独立 5V 供电、共地和 PA6 波形是否正常：
 * 上电有这个动作说明脉宽已经送到舵机；没有则先查接线/供电，不要再怀疑轮令。
 * 0=关闭自检（例如舵机臂会碰到车身时）。 */
#define SERVO_BOOT_TEST         1u  /* 定义编译期常量或宏 SERVO_BOOT_TEST。 */

/* ============================= OLED (I2C1 重映射 PB8/PB9) ============================= */
#define OLED_I2C              I2C1  /* 定义编译期常量或宏 OLED_I2C。 */
#define OLED_PORT             GPIOB  /* 定义编译期常量或宏 OLED_PORT。 */
#define OLED_SCL_PIN          GPIO_Pin_8  /* 定义编译期常量或宏 OLED_SCL_PIN。 */
#define OLED_SDA_PIN          GPIO_Pin_9  /* 定义编译期常量或宏 OLED_SDA_PIN。 */
#define OLED_I2C_ADDR         0x78          /* SPL I2C_Send7bitAddress 使用左移后的地址 */

/* ============================= 遥测串口 USART3 (PB10/PB11) ============================= */
/*
 * USART3 不仅可以接 HC-05，也可以直接接 USB-TTL：
 *   PB10 = TX，PB11 = RX，GND 必须共地。
 *
 * main.c 只有在该宏为 1 时才会初始化 USART3，并发送 FireWater 遥测；
 * 同时接收 VOFA+ 发来的 PID 调参命令。当前使用 USB-TTL，因此必须打开。
 */
#define USE_BLUETOOTH          1             /* 1=启用 USART3 遥测；可接 HC-05 或 USB-TTL */
#define BT_USART              USART3  /* 定义编译期常量或宏 BT_USART。 */
#define BT_PORT               GPIOB  /* 定义编译期常量或宏 BT_PORT。 */
#define BT_TX_PIN             GPIO_Pin_10  /* 定义编译期常量或宏 BT_TX_PIN。 */
#define BT_RX_PIN             GPIO_Pin_11  /* 定义编译期常量或宏 BT_RX_PIN。 */
#define BT_BAUD               115200u       /* USB-TTL/VOFA+ 高速遥测波特率 */

/* ============================= 控制周期（SysTick） ============================= */
#define CONTROL_PERIOD_MS     10u  /* 定义编译期常量或宏 CONTROL_PERIOD_MS。 */
#define MID_PREDICT_TICKS     (200u / CONTROL_PERIOD_MS) /* 中排短时估计窗口，待实车标定 */
#define SENSOR_ROW_GAP_MM     120u /* 用户实测约120mm：两排感光点中心沿车长方向的间距 */

#define START_DELAY_MS         500u          /* 自动起步延时，缩短启动等待 */

/* ============================= 时间 / 路程统计（待标定） ============================= */
/* 时间：SysTick 累加；路程：AT8236 读回编码器计数 × 轮周换算 */
#define ENCODER_COUNTS_PER_WHEEL_REV 2496u  /* 13线×4倍频×48减速比 = 2496（手册确认） */
#define WHEEL_DIAMETER_MM       65u          /* 轮径 mm，待实测 */
#define WHEEL_CIRCUMFERENCE_MM_Q  ((uint32_t)(WHEEL_DIAMETER_MM * 31416u / 10000u))  /* 定义编译期常量或宏 WHEEL_CIRCUMFERENCE_MM_Q。 */

/* ============================= 分段速度（待整定） ============================= */
#define TRACK_REFERENCE_SPEED  285          /* 已跑通赛道的基准，用于计算左右轮的比例 */
#define BASE_SPEED_STRAIGHT    480          /* 循迹目标轮速绝对值上限 */
#define CONNECTOR_FOLLOW_LIMIT 340          /* 连接段后半程窄线的单轮上限；宽线仍提前收速 */
#define CONNECTOR_CURVE_SPEED  155          /* 连接段普通弯道，两侧差速前的前进目标 */
#define CONNECTOR_FAST_MM      800u         /* 下圆出口起算，只加速连接段的前一段轮程 */
#define CROSS_FORWARD_MS       160u         /* 全黑首次出现后，短时保持直行 */
#define CROSS_FORWARD_MAX_MS   450u         /* 未确认出口时，盲直行的最长时间 */
#define SMALL_LOOP_SPEED       (TRACK_REFERENCE_SPEED * 4 / 5)  /* 228, constant axle mean */
#define SMALL_LOOP_GAIN_PCT    150          /* Scale only the steering component. */
#define CROSS_TURN_STEP        20           /* Wheel-command change per control tick. */
#define LOOP_ALIGN_SPEED       100          /* 环岛和左上小圈对正，独立于下方直穿十字 */
#define FINISH_RUN_MM          100u   /* 确认终点后的匀速直行距离，单位毫米 */
#define BASE_SPEED_CURVE       65           /* 普通圆弧外侧探头压线时的前进量 */
#define ARC_INNER_MIN          80           /* 内轮持续滚动的试验目标，需带载标定 */
/* 阅读常量先看单位：_MS 是毫秒，_MM 是毫米，_TICKS 是控制周期数。
 * 以 10 ms 为一拍，250 ms 就是 25 拍。
 * 轮速命令 100 表示板端目标 0.100。 */
#define TURN_ASSIST_WAIT_MS   250u          /* 新编码器帧持续显示几乎没有位移，才允许助力 */
#define TURN_STALL_STOP_MS    700u          /* 持续无进展时撤掉驱动，单位毫秒 */
#define TURN_ASSIST_STEP       30           /* 只给受阻侧增加的闭环速度命令，单位为千分之一 */
#define CENTER_APPROACH_STEER  43           /* 内侧探头已压线时的转向量，三倍后为129 */
#define BASE_SPEED_ALIGN      130           /* 内侧探头压线或车头刚回中时的基础速度 */
#define LOST_SEARCH_SPEED      50           /* 丢线前进目标0.05 */
/* 丢线容忍周期数（10ms/周期）：短暂丢线保持转向并降速，持续丢线才停车 */
/* 短赛道配速先修正普通弯和下环的差速，再做比例限幅，保留 PID 和终点定位参数。
 * 先看控制器输出，再看编码器实际响应。以下目标按65 mm轮径、2496计数/圈换算。
 * PACE_ENABLE 改成 0 可关闭提速，便于和原车对比。这里没有60秒强制停车逻辑。 */
#define PACE_ENABLE              1u    /* 1 自动标定，0 保持原有的轮速控制。 */
#define PACE_LEARN_COMMAND      220     /* 收到有效回包但还未测出轮速时，匀速标定用的直道轮令上限。 */
#define PACE_ROAD_MM_S         205u    /* 普通直道与轻微偏航共用同一上限。 */
#define PACE_FORK_MM_S         155u    /* 下十字过后预先收速，留时间区分两个分叉。 */
#define PACE_ENTRY_MM_S        120u    /* 第一处分叉至真正入环的前进上限。 */
#define PACE_CRUISE_MM_S       245u    /* 短赛道统一车身速度上限，不为起步或出岛直线另加冲刺档。 */
#define PACE_BEND_MM_S         285u    /* 弯道差速按原基准换算，左右轮均值仍受统一上限保护。 */
#define PACE_RING_MM_S         205u    /* 下环稳定弧段以原基准130为参考。 */
#define PACE_SMALL_MM_S        230u    /* 交叉小圈不沿用长直道的倍率。 */
#define PACE_RING_GAP_MS       140u    /* 稳定跟弧扫过探头间隙时，最多沿用原倍率14拍。 */
#define RING_RESERVE            71u    /* 圆弧半差速33，左二单独见线时再加38，先给外轮留足位置。 */
#define SMALL_LOOP_INNER_DIFF  128     /* 内侧探头的目标半差速，进入小圈前给外轮预留同等余量。 */
#define SMALL_LOOP_FINE_STEP    14     /* 中间三路提供细调，最外侧仍用 CROSS_TURN_STEP。 */
#define PACE_APPROACH_CM        36u    /* 近障确认前留出减速区，仍沿线修正方向。 */
#define PACE_CONFIRM_MM_S       65u    /* 进入障碍确认前的估计车速上限。 */
#define PACE_APPROACH_MM_S     155u    /* 近障直行的目标速度上限。 */
#define PACE_GUARD_FACTOR      850u    /* 入口、出口和接近障碍物时每单位指令约0.85 mm/s。 */
#define PACE_AVOID_FACTOR     1000u    /* 绕障按保守的轮速换算，角度和行程仍由原有反馈确认。 */
#define PACE_MAX_WHEEL_MM_S    520u    /* 单侧轮缘估计上限，不因追时间继续加速。 */
#define PACE_GAIN_MIN          210u    /* 直行测得的增益太小可能是堵转或编码器参数有误。 */
#define PACE_GAIN_MAX         1400u    /* 超过合理范围的计数变化不参与标定。 */
#define PACE_GAP_BRIDGE_MS      80u    /* 普通窄线上短暂扫过两个探头之间的空隙，最多8拍保持原倍率。 */
#define PACE_FEEDBACK_FADE_MS   70u    /* 接近回包超时前，用最后7拍撤回额外倍率。 */
#define PACE_AVOID_RISE_MM_S    12u    /* 避障从静止启动时，估计轮缘速度每10 ms最多增加12 mm/s。 */
#define PACE_STALE_MS          220u    /* 超过两个普通回包间隔没有反馈就退出提速。 */
#define PACE_MAX_Q8           1472u    /* 仅慢底盘跟圆弧可能用到5.75倍，仍受单轮与车身上限约束。 */
#define PACE_YAW_DIFF_MM_S      250u    /* 普通弯和短时找线的左右轮速差参考上限，150 mm轮距约1.67 rad/s。 */
#define PACE_RISE_MM_S            5u    /* 短直道每10 ms估算前进速度只增加5 mm/s，入弯减速不受限。 */
#define PACE_AVOID_MAX_Q8     1024u    /* 避障最高倍率为4，转角接近目标时再收速。 */
#define PACE_RISE_Q8            14u    /* 巡航每10 ms最多加14/256倍，低轮令绕障可加两倍步长。 */
#define PACE_FALL_Q8            32u    /* 收速快于提速，停车不经过斜坡。 */
#define DRIVER_COMMAND_LIMIT   (PACE_ENABLE ? 955 : 480) /* 电机串口的最终限幅，协议满量程1000。 */
#define TRACK_SPEED_LIMIT     BASE_SPEED_STRAIGHT /* 包括加速后的外轮 */
#define CORNER_WHEEL_LIMIT    280           /* 锁定转弯时的单轮上限 */
#define LINE_TURN_RAMP_PER_SEC 100u         /* 持续偏向同侧时，每秒增加的单侧轮速修正 */
#define LINE_TURN_RAMP_MAX      40u         /* 最多额外加减40，防止窄线长期偏在两探头之间 */
#define SEARCH_WHEEL_LIMIT    115           /* 急转和找线继续使用原单轮上限 */
#define BRANCH_WHEEL_LIMIT    305           /* Ω入口专用轮速上限，保留换向斜坡 */
#define BRANCH_INNER_STEP       9           /* 入支路内轮每10ms最多降低0.009，加快越过零速区 */
#define BRANCH_GUARD_MS       700u          /* 确认分支后暂时抑制交叉口覆盖 */
#define LOWER_COMMIT_TICKS    (450u / CONTROL_PERIOD_MS) /* 下圆入口最短沿弧时间 */
#define RING_REFERENCE_SPEED  255           /* 低速参考工程的下环轮令基准 */
#define LOWER_ENTRY_HALF_DIFF  50           /* 下环入口：每侧相对平均轮速的偏移量 */
#define UPPER_LOOP_LIMIT      150           /* 连接段里程停更时的保护上限 */
#define LOWER_ROLL_TICKS      (700u / CONTROL_PERIOD_MS) /* 优先两侧向前滚入下圆 */
#define CORNER_RADIUS_MM 150 /* 普通直角圆弧半径，单位毫米。 */
#define LOWER_RING_RADIUS_MM 320 /* 下圆中心线半径，用于入口左右轮差速。 */
#define LOWER_EXIT_DELAY_TICKS (3000u / CONTROL_PERIOD_MS) /* 切点附近不重复判出圆 */
/* 按几何模型接近整圈才允许提交出口。6.05 rad约347度；
 * 这是轮程估计，不是航向传感器的实测角度。 */
#define LOWER_TANGENT_COUNTS(radius_mm) ((uint32_t)(radius_mm) * 605u * \
    ENCODER_COUNTS_PER_WHEEL_REV / (100u * WHEEL_CIRCUMFERENCE_MM_Q))  /* 定义编译期常量或宏 LOWER_TANGENT_COUNTS(radius_mm。 */
/* 出圆窗口按"车身净转角"开放，而不是按假定半径折算的里程。
 * 左右前轮行程差除以轮距就是净转角：差值 = AVOID_TRACK_MM × 角度。
 * 840 mm / 150 mm = 5.6 rad（约0.89圈），早于常见环岛出口（0.7～1 圈），
 * 又已经越过入口切点区域，不会把来路的底边直线当成出口。
 * 用转角后，环岛偏大或偏小都在同一几何位置开窗；原来按 320 mm 半径折算的
 * 1225 mm 在半径较小的环岛上要到第二圈才满足，正是"绕两圈才出去"的来源。 */
#define LOWER_EXIT_ARC_MM      (AVOID_TRACK_MM * 56u / 10u) /* 5.6 rad × 轮距 */
/* 编码器计数里的同一门槛，避免在控制周期里做毫米换算和 32 位乘法溢出。 */
#define LOWER_EXIT_ARC_COUNTS  ((int32_t)((uint32_t)LOWER_EXIT_ARC_MM * \
                               ENCODER_COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_MM_Q))  /* 定义编译期常量或宏 LOWER_EXIT_ARC_COUNTS。 */
#define BRANCH_TURN_TICKS     (120u / CONTROL_PERIOD_MS) /* 命令形成反向差速后保持120ms */
#define AXLE_STEER_GAIN_Q8    768           /* 两轴统一3倍差速，先增益后平滑 */
#define ARC_CENTER_TICKS      15u           /* 前排持续居中150ms可达到直线巡航目标 */
#define ARC_OUTER_TICKS        8u           /* 单侧外沿持续80ms后进入急转 */
#define TRACK_STEER_LIMIT      85           /* 加大差速缩小半径，单轮仍限制为0.09 */
#define LINE_LOST_TIMEOUT_MS   2000u        /* 真正全白持续2秒才锁定停车 */
#define PIVOT_TURN_SPEED       75           /* 锁定急弯基础半轮差，千分之一单位 */
#define TURN_TIMEOUT_TICKS    (10000u / CONTROL_PERIOD_MS) /* 急转总时限10秒 */
#define TURN_CENTER_CONFIRM   3u            /* B连续有效3个控制周期才退出转弯 */
#define CONNECTOR_CRUISE_SPEED 370           /* 出下环到上交点连接段的巡航上限 */
#define CONNECTOR_FAST_VOTES  15u           /* 长连接段两排连续居中150ms */
#define OUTPUT_RAMP_ACCEL     6              /* 每拍最大加速量（原6） */
#define OUTPUT_RAMP_DECEL     8              /* 每拍最大减速量（原8） */
/* 转向方向符号：+1 或 -1，用于匹配"误差方向"与"实际转向" */
#define STEER_SIGN            (-1)  /* 定义编译期常量或宏 STEER_SIGN。 */
/* 普通四轮差速：中排对左右轮半差速的最大修正，单位与轮速指令相同。 */
#define MID_HEADING_LIMIT      16  /* 定义编译期常量或宏 MID_HEADING_LIMIT。 */
#define LOOP_BIAS_LIMIT        16           /* 环内维持曲率的半差速上限 */

/* ============================= 转向 PID 参数（位置式 PD+I，待整定） =============================
 * Q8 定点：实际增益 = 常量/256。误差已 ×100（约 ±200）。
 * 整定：先 BASE_SPEED 走直线 → KP 不蛇形 → KI 消跑偏 → KD 抑过冲。 */
#define PID_KP_Q8             176           /* 实际 Kp = 176/256，先从小增益开始 */
#define PID_KI_Q8             0             /* 循迹先不用积分，避免丢线时累积 */
#define PID_KD_Q8             32            /* 实际 Kd = 32/256，抑制摆动 */
#define PID_DEAD_ZONE         20  /* 定义编译期常量或宏 PID_DEAD_ZONE。 */
#define PID_I_ENABLE_THRESHOLD 100       /* 只有|误差|不超过该值时才累加积分 */
#define PID_I_MAX             50000  /* 定义编译期常量或宏 PID_I_MAX。 */
#define PID_OUT_MAX             80           /* PID 转向输出上限，实际约为±0.08 */
#define PID_OUT_FILTER_Q8     224           /* 输出低通滤波 Q8：256=不过滤 */

/* 电机方向校正：目标速度为正而实际向后转时改为 -1。 */
#define AT8236_FL_SIGN           (-1)     /* D：前左，实测 +命令后退 */
#define AT8236_FR_SIGN           (-1)     /* C：前右 */
#define AT8236_RL_SIGN           (-1)     /* B：后左，实测 +命令后退 */
#define AT8236_RR_SIGN           (-1)     /* A：后右 */

/* 基础速度（向后兼容） */
#define BASE_SPEED            BASE_SPEED_STRAIGHT  /* 定义编译期常量或宏 BASE_SPEED。 */

/* ============================= 避障（发挥，待实测标定） ============================= */
#define AVOID_ENABLE          1u    /* 0=单独验证循迹，1=在直线上自动避障 */
#define OBSTACLE_STOP_CM      22u   /* 从探头面起量；连续两次进入此范围才开始左绕 */
#define AVOID_SIDE_LINE_NEAR_CM 20u /* 前排中央/偏侧单线在 20cm 内允许绕障 */
#define OBSTACLE_BRAKE_CM     10u   /* 已贴近障碍时，首次回波就停车确认 */
#define AVOID_CONFIRM_SPEED   110   /* 等下一帧超声波时的前进指令，约一个70ms测距周期 */
#define AVOID_AHEAD_CM        65u   /* 前方障碍的判定距离 */
#define AVOID_PHASE_SETTLE_MS 200u  /* 换向时等待新轮程的常规窗口，满足条件可提前结束。 */
#define AVOID_ENCODER_TIMEOUT_MS 700u /* 编码器帧丢失容忍时间，原700ms */
#define AVOID_GAP_LIMIT_CM    65u   /* 断线接近允许的盲走距离基准 */
#define AVOID_GAP_SPEED       95    /* 断线靠近时的基础轮令，按已标定车速换算。 */
#define AVOID_GAP_CONFIRM_TICKS 5u  /* 连续丢线多少拍才允许断线接近 */
#define AVOID_TRACK_MM        150u  /* 两侧轮胎中心距；原地转向还受轮胎滑动影响 */
#define AVOID_LEG_MIN_RAD     1.04720f /* 60度：回切时确保有足够朝向原道的分量 */
#define AVOID_RETURN_EXTRA_RAD 0.069813f /* 仅回切增加4度 */
#define AVOID_LEG_MAX_RAD     1.36136f /* 78度：近距离起绕时的最大斜行角 */
#define AVOID_OFFSET_MM        13u  /* 左转后纯直行约1.3厘米，随后边滚动边回正 */
#define AVOID_SIDE_MM         240u  /* 线到障碍左缘100 + 半车宽85 + 55mm余量，给侧向扫掠留空间 */
#define AVOID_APPROACH_GRACE_MS 500u /* 中央接线前额外允许的低速斜行时间 */
#define AVOID_RETURN_EXTRA_MS (200u + AVOID_APPROACH_GRACE_MS)  /* 定义编译期常量或宏 AVOID_RETURN_EXTRA_MS。 */
#define AVOID_BACK_TRIM_RAD 0.331613f /* 斜行补角由4度增加至19度，接线后立即结束 */
#define AVOID_BACK_TRIM_MM 145u  /* 定义编译期常量或宏 AVOID_BACK_TRIM_MM。 */
#define AVOID_BACK_LIMIT_MM 540u /* 回线斜行的上限，达到后进入复核，不是要求直走的距离。 */
#define AVOID_RETURN_EXTRA_SPEED 95  /* 定义编译期常量或宏 AVOID_RETURN_EXTRA_SPEED。 */
#define AVOID_HANDOFF_MS 150u /* 已确认回线后的纠偏过渡 */
#define AVOID_BACK_SPEED_INCREMENT 20 /* S7 向原线斜行及末段接近时的速度增量 */
#define AVOID_LANE_MM          35u  /* 回线时底盘中心和前排相对原直线的容许横向误差 */
#define AVOID_VERIFY_MM        45u  /* 回线行程基准，普通验证取约一半，严格满足提前交接条件时取三分之一。 */
#define AVOID_OBJECT_MM        20u  /* 用户估测：沿行驶方向约20mm；横向宽约300mm */
#define AVOID_SONAR_AHEAD_MM    5u  /* 用户估测：探头正面位于车身中心前约5mm */
#define AVOID_HALF_BODY_MM    105u  /* 按原车尾余量估算的半车长，可按实测调整 */
/* 平行行程足够后重新侧扫。仍有近障就继续让行，受最大旁通行程限制。 */
#define AVOID_SIDE_PRESENT_CM  40u   /* 侧区有效回波 <=40cm 视为障碍仍在附近 */
#define AVOID_RETURN_MARGIN_MM  72u    /* 越过障碍远端后，为斜向回切留出的前进分量。 */
#define AVOID_BYPASS_HARD_EXTRA_MM 150u  /* 定义编译期常量或宏 AVOID_BYPASS_HARD_EXTRA_MM。 */
/* 避障扫掠的角度范围、步长和每步停稳/测距时间。 */
#define SERVO_SWEEP_HIGH_DEG   SERVO_FRONT_DEG  /* 定义编译期常量或宏 SERVO_SWEEP_HIGH_DEG。 */
#define SERVO_SWEEP_LOW_DEG    SERVO_AVOID_LOOK_DEG   /* 从正前向右扫80° */
#define SERVO_SWEEP_STEP_DEG   30u  /* 定义编译期常量或宏 SERVO_SWEEP_STEP_DEG。 */
#define SERVO_SWEEP_SETTLE_MS  100u  /* 定义编译期常量或宏 SERVO_SWEEP_SETTLE_MS。 */
#define SERVO_SWEEP_MEASURE_MS 120u  /* 定义编译期常量或宏 SERVO_SWEEP_MEASURE_MS。 */
/* 扫掠正前方的安全阈值。右侧测距用于决定是否继续前行让开障碍。 */
#define AVOID_SWEEP_FRONT_MARGIN_DEG 10u  /* 定义编译期常量或宏 AVOID_SWEEP_FRONT_MARGIN_DEG。 */
#define AVOID_SPEED           125  /* 定义编译期常量或宏 AVOID_SPEED。 */
#define AVOID_PIVOT_SPEED     105  /* 定义编译期常量或宏 AVOID_PIVOT_SPEED。 */
#define AVOID_RETURN_ASSIST   145   /* 回切右转、横穿及回正时，受阻侧的限幅速度命令 */
#define AVOID_PIVOT_ASSIST    150   /* 转弯起步慢且仍有编码器回传时的限幅助力 */
/* 右转回线的左侧候选探头，中央窄线另行确认（bit0/bit1）。
 * 若实车探头左右装反，把掩码改成 0x18（bit3/bit4）即可；
 */
#define AVOID_REJOIN_MASK     0x03  /* 定义编译期常量或宏 AVOID_REJOIN_MASK。 */
#define AVOID_SEEK_SCAN_TURN  90    /* 找线阶段原地扫线差速 */
#define AVOID_REJOIN_EARLY_RAD   0.175f /* 已核实中央、位姿和双轮行程时，约10度内让普通循迹接手。 */
#define AVOID_REJOIN_ALIGNED_RAD 0.070f /* 约4度，前后排相隔120 mm时横向差约8.4 mm。 */
#define AVOID_REJOIN_HANDOFF_RAD 0.18f  /* 定义编译期常量或宏 AVOID_REJOIN_HANDOFF_RAD。 */
#endif /* __CAR_CONFIG_H */



