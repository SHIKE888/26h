#pragma once
#include "line_loop.h"
#define TRACK_BASE_SPEED_DEFAULT 760
#define TRACK_BASE_SPEED_DUAL 600
#define DUAL_TIMEOUT_8S 800
#define DUAL_TIMEOUT_30S 3000

typedef struct {
    LineLoop line;
    int32_t base_speed;
    uint8_t running;
} TrackCtrl;
extern TrackCtrl g_track;
void Track_Init(void);
void Track_Start(int32_t speed);
void Track_Stop(void);
void Track_SetBaseSpeed(int32_t speed);
uint8_t Track_Process(uint8_t mask, uint32_t ticks);
