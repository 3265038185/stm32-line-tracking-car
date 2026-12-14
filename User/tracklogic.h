#ifndef TRACKLOGIC_H
#define TRACKLOGIC_H

#include "stm32f10x.h"

/* 路线位置由 main.c 管理。这里仅管理起步与停车，不重复识别十字。 */
typedef enum { RUN_IDLE, RUN_LINEFOLLOW, RUN_FINISH } run_state_t;
typedef enum { END_WAIT, END_DRIVE, END_STOPPED } finish_phase_t;

typedef struct {
    run_state_t state;
    finish_phase_t phase;
    uint32_t finish_time_ms, finish_dist_mm;
} track_t;

void track_init(track_t *t);
run_state_t track_step(track_t *t, uint32_t elapsed_ms, uint8_t scanning);
#endif
