#ifndef TRACKLOGIC_H  /* 未定义此宏时才编译下文。 */
#define TRACKLOGIC_H  /* 标记本头文件已展开或启用该编译选项。 */

#include "stm32f10x.h"  /* 引入stm32f10x.h中的接口与类型。 */

/* 路线位置由 main.c 管理。这里仅管理起步与停车，不重复识别十字。 */
typedef enum { RUN_IDLE, RUN_LINEFOLLOW, RUN_FINISH } run_state_t;  /* 为一组相关字段或取值定义类型。 */
typedef enum { END_WAIT, END_DRIVE, END_STOPPED } finish_phase_t;  /* 为一组相关字段或取值定义类型。 */

typedef struct {  /* 为一组相关字段或取值定义类型。 */
    run_state_t state;  /* 声明运行阶段。 */
    finish_phase_t phase;  /* 声明停车阶段。 */
    uint32_t finish_time_ms, finish_dist_mm;  /* 正常停车时锁定的本趟耗时和车身中心路程，单位为 ms 和 mm。 */
} track_t;

void track_init(track_t *t);  /* 接口用途：清除上一次运行记录。 */
run_state_t track_step(track_t *t, uint32_t elapsed_ms, uint8_t scanning);  /* 接口用途：检查起步延时和扫描状态，更新运行阶段。 */
#endif  /* 结束条件编译范围。 */
