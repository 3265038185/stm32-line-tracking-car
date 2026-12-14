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
#include "stm32f10x.h"

void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }
void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }
void GPIO_StructInit(GPIO_InitTypeDef *g) { (void)g; }
void GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g) { (void)p; (void)g; }
void GPIO_SetBits(GPIO_TypeDef *p, uint16_t pins) { (void)p; (void)pins; }
void GPIO_PinRemapConfig(uint32_t r, FunctionalState s) { (void)r; (void)s; }
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *p, uint16_t pin) { (void)p; (void)pin; return 0; }

void USART_StructInit(USART_InitTypeDef *u) { (void)u; }
void USART_Init(USART_TypeDef *p, USART_InitTypeDef *u) { (void)p; (void)u; }
void USART_Cmd(USART_TypeDef *p, FunctionalState s) { (void)p; (void)s; }
void USART_ITConfig(USART_TypeDef *p, uint16_t it, FunctionalState s) { (void)p; (void)it; (void)s; }

void NVIC_Init(NVIC_InitTypeDef *n) { (void)n; }
void NVIC_PriorityGroupConfig(uint32_t g) { (void)g; }

void TIM_TimeBaseStructInit(TIM_TimeBaseInitTypeDef *t) { (void)t; }
void TIM_TimeBaseInit(TIM_TypeDef *t, TIM_TimeBaseInitTypeDef *i) { (void)t; (void)i; }
void TIM_Cmd(TIM_TypeDef *t, FunctionalState s) { (void)t; (void)s; }
uint16_t TIM_GetCounter(TIM_TypeDef *t) { (void)t; return 0; }

void EXTI_StructInit(EXTI_InitTypeDef *e) { (void)e; }
void EXTI_Init(EXTI_InitTypeDef *e) { (void)e; }
void GPIO_EXTILineConfig(uint8_t port, uint8_t pin) { (void)port; (void)pin; }
ITStatus EXTI_GetITStatus(uint32_t line) { (void)line; return RESET; }
void EXTI_ClearITPendingBit(uint32_t line) { (void)line; }

void oled_init(void) { }
void oled_clear(void) { }
void oled_service(void) { }
void ultrasonic_init(void) { }

/* SG90 云台：桌面回放不驱动舵机，扫描保持空闲，不影响原有用例。 */
void servo_init(void) { }
void servo_set_angle(uint8_t deg) { (void)deg; }
uint8_t servo_get_angle(void) { return 0; }
void servo_scan_request(void) { }
uint8_t servo_scan_active(void) { return 0; }
void servo_scan_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; }
uint8_t servo_scan_take_done(void) { return 0; }
uint16_t servo_scan_min_cm(void) { return 0; }
uint8_t servo_scan_min_deg(void) { return 0; }
void servo_radar_step(uint32_t now, int16_t echo_cm, uint8_t allow)
{ (void)now; (void)echo_cm; (void)allow; }
uint8_t servo_radar_active(void) { return 0; }
uint8_t servo_at_front(void) { return 1; }
uint8_t servo_side_ready(void) { return 0; }
uint8_t servo_radar_take_done(void) { return 0; }
uint16_t servo_radar_min_cm(void) { return 0; }
uint8_t servo_radar_min_deg(void) { return 0; }
void oled_show_side(int16_t cm, uint8_t stage, uint8_t angle)
{ (void)cm; (void)stage; (void)angle; }
void servo_sweep_begin(uint32_t now) { (void)now; }
void servo_sweep_stop(uint32_t now) { (void)now; }
int16_t servo_sweep_step(uint32_t now, int16_t echo_cm) { (void)now; (void)echo_cm; return -1; }
uint8_t servo_sweep_active(void) { return 0; }
uint8_t servo_sweep_take_cycle(int16_t *min_cm, uint8_t *min_deg)
{ (void)min_cm; (void)min_deg; return 0; }
uint8_t servo_sweep_front_blocked(void) { return 0; }
void oled_show_distance(uint16_t cm, uint8_t stage, int16_t error, uint8_t mask,
                        uint8_t flags, uint8_t centered, uint8_t raw,
                        uint8_t at_front, uint8_t servo_angle)
{ (void)cm; (void)stage; (void)error; (void)mask; (void)flags; (void)centered;
  (void)raw; (void)at_front; (void)servo_angle; }
