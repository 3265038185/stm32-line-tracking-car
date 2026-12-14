#include "tracklogic.h"  /* 引入tracklogic.h中的接口与类型。 */
#include "car_config.h"  /* 引入car_config.h中的接口与类型。 */

void track_init(track_t *t)  /* 接口用途：清除上一次运行记录。 */
{
    t->state = RUN_IDLE;  /* 设置运行阶段，取值为待机。 */
    t->phase = END_WAIT;  /* 设置停车阶段，取值为等待终点。 */
    t->finish_time_ms = t->finish_dist_mm = 0;  /* 计算并保存终点时间毫秒。 */
}

run_state_t track_step(track_t *t, uint32_t elapsed_ms, uint8_t scanning)  /* 接口用途：检查起步延时和扫描状态，更新运行阶段。 */
{
    if (t->state == RUN_IDLE && t->phase != END_STOPPED &&
        !scanning && elapsed_ms >= START_DELAY_MS)  /* 所列条件同时成立时。 */
        t->state = RUN_LINEFOLLOW;  /* 设置运行阶段，取值为正常循迹。 */
    return t->state;  /* 返回运行阶段。 */
}
