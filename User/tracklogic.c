#include "tracklogic.h"
#include "car_config.h"

void track_init(track_t *t)
{
    t->state = RUN_IDLE;
    t->phase = END_WAIT;
    t->finish_time_ms = t->finish_dist_mm = 0;
}

run_state_t track_step(track_t *t, uint32_t elapsed_ms, uint8_t scanning)
{
    if (t->state == RUN_IDLE && t->phase != END_STOPPED &&
        !scanning && elapsed_ms >= START_DELAY_MS)
        t->state = RUN_LINEFOLLOW;
    return t->state;
}
