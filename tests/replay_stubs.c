/* 桌面回放测试用的外设桩。
 *
 * track_replay.c 把 User/main.c 当普通 C 代码在 PC 上编译，
 * 但 main.c 里的初始化函数会调用 STM32 标准外设库（SPL）。
 * 桌面环境没有这些寄存器，所以这里给出空的实现；
 * 回放真正需要的 GPIO 读数、串口发送、超声波回波由 track_replay.c
 * 自己模拟，不会走到这些桩函数。
 *
 * 仅用于 PC 回放，不参与 Keil 固件编译。
 */
#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }  /* 接口用途：配置外设时钟，访问寄存器前先确保时钟已开启。 */
void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }  /* 接口用途：配置外设时钟，访问寄存器前先确保时钟已开启。 */
void GPIO_StructInit(GPIO_InitTypeDef *g) { (void)g; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g) { (void)p; (void)g; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void GPIO_SetBits(GPIO_TypeDef *p, uint16_t pins) { (void)p; (void)pins; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void GPIO_PinRemapConfig(uint32_t r, FunctionalState s) { (void)r; (void)s; }  /* 接口用途：设置外设引脚复用方式。 */
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *p, uint16_t pin) { (void)p; (void)pin; return 0; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */

void USART_StructInit(USART_InitTypeDef *u) { (void)u; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void USART_Init(USART_TypeDef *p, USART_InitTypeDef *u) { (void)p; (void)u; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void USART_Cmd(USART_TypeDef *p, FunctionalState s) { (void)p; (void)s; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void USART_ITConfig(USART_TypeDef *p, uint16_t it, FunctionalState s) { (void)p; (void)it; (void)s; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */

void NVIC_Init(NVIC_InitTypeDef *n) { (void)n; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void NVIC_PriorityGroupConfig(uint32_t g) { (void)g; }  /* 接口用途：配置中断 NVIC_PriorityGroupConfig。 */

void TIM_TimeBaseStructInit(TIM_TimeBaseInitTypeDef *t) { (void)t; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void TIM_TimeBaseInit(TIM_TypeDef *t, TIM_TimeBaseInitTypeDef *i) { (void)t; (void)i; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void TIM_Cmd(TIM_TypeDef *t, FunctionalState s) { (void)t; (void)s; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
uint16_t TIM_GetCounter(TIM_TypeDef *t) { (void)t; return 0; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */

void EXTI_StructInit(EXTI_InitTypeDef *e) { (void)e; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void EXTI_Init(EXTI_InitTypeDef *e) { (void)e; }  /* 声明外设配置结构体，填好字段后再传给初始化函数。 */
void GPIO_EXTILineConfig(uint8_t port, uint8_t pin) { (void)port; (void)pin; }  /* 接口用途：调用 GPIO_EXTILineConfig。 */
ITStatus EXTI_GetITStatus(uint32_t line) { (void)line; return RESET; }  /* 接口用途：配置外部中断 EXTI_GetITStatus。 */
void EXTI_ClearITPendingBit(uint32_t line) { (void)line; }  /* 接口用途：配置外部中断 EXTI_ClearITPendingBit。 */

void oled_init(void) { }  /* 接口用途：初始化屏幕并执行一次物理清屏。 */
void oled_clear(void) { }  /* 接口用途：清除待显示的文字。 */
void oled_service(void) { }  /* 接口用途：在控制间隙刷新最多两个字符。 */
#ifdef REPLAY_SERVO
/* 联合回放直接执行舵机扫掠和等待逻辑。两项测距输入由赛道模型提供，
 * 因此给带寄存器访问的同名函数单独命名，避免链接时与模型重名。 */
#define ultrasonic_poll hardware_ultrasonic_poll
#define ultrasonic_get_distance_cm hardware_ultrasonic_get_distance_cm
#include "../User/ultrasonic.c"
void TIM_SetCompare1(TIM_TypeDef *timer, uint16_t pulse)
{
    (void)timer; (void)pulse;  /* 主机不写硬件 PWM 寄存器。 */
}
#else
void ultrasonic_init(void) { }  /* 接口用途：设置测距引脚、微秒计时器与外部中断。 */

/* SG90 云台：桌面回放不驱动舵机，扫描保持空闲，不影响原有用例。 */
void servo_init(void) { }  /* 接口用途：配置舵机PWM并执行上电动作。 */
void servo_set_angle(uint8_t deg) { (void)deg; }  /* 接口用途：设置舵机目标角。 */
uint8_t servo_get_angle(void) { return 0; }  /* 接口用途：控制舵机 servo_get_angle。 */
void servo_scan_request(void) { }  /* 接口用途：控制舵机 servo_scan_request。 */
uint8_t servo_scan_active(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_active。 */
void servo_scan_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; }  /* 接口用途：推进非阻塞扫描状态机。 */
uint8_t servo_scan_take_done(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_take_done。 */
uint16_t servo_scan_min_cm(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_min_cm。 */
uint8_t servo_scan_min_deg(void) { return 0; }  /* 接口用途：控制舵机 servo_scan_min_deg。 */
void servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow)  /* 接口用途：控制舵机 servo_radar_step。 */
{ (void)now; (void)echo_cm; (void)allow; }
uint8_t servo_radar_active(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_active。 */
uint8_t servo_at_front(void) { return 1; }  /* 接口用途：控制舵机 servo_at_front。 */
uint8_t servo_side_ready(void) { return 0; }  /* 接口用途：控制舵机 servo_side_ready。 */
uint8_t servo_radar_take_done(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_take_done。 */
uint16_t servo_radar_min_cm(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_min_cm。 */
uint8_t servo_radar_min_deg(void) { return 0; }  /* 接口用途：控制舵机 servo_radar_min_deg。 */
#endif
void oled_show_side(int16_t cm, uint8_t stage, uint8_t angle)  /* 接口用途：更新显示 oled_show_side。 */
{ (void)cm; (void)stage; (void)angle; }
#ifndef REPLAY_SERVO
void servo_sweep_begin(uint32_t now) { (void)now; }  /* 接口用途：启动右侧扫描。 */
void servo_sweep_stop(uint32_t now) { (void)now; }  /* 接口用途：停止侧扫并让探头回正。 */
int16_t servo_sweep_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; return -1; }  /* 接口用途：处理当前回波并推进侧扫。 */
uint8_t servo_sweep_active(void) { return 0; }  /* 接口用途：控制舵机 servo_sweep_active。 */
uint8_t servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg)  /* 接口用途：控制舵机 servo_sweep_take_cycle。 */
{ (void)min_cm; (void)min_deg; return 0; }
uint8_t replay_front_check, replay_front_block;
uint8_t servo_sweep_checking(void) { return replay_front_check; }
uint8_t servo_sweep_front_blocked(void) { return replay_front_block; }  /* 接口用途：控制舵机 servo_sweep_front_blocked。 */
#endif
void oled_show_distance(uint16_t cm, uint8_t stage, int16_t error, uint8_t mask,
                        uint8_t flags, uint8_t centered, uint8_t raw,
                        uint8_t at_front, uint8_t servo_angle)  /* 接口用途：更新显示 oled_show_distance。 */
{ (void)cm; (void)stage; (void)error; (void)mask; (void)flags; (void)centered;
  (void)raw; (void)at_front; (void)servo_angle; }  /* 显式忽略该值，保留同一调用接口。 */
