#include "track.h"
#include "motor.h"

TrackCtrl g_track;
void Track_Init(void) { g_track = (TrackCtrl){0}; }
void Track_Start(int32_t speed)
{
    g_track = (TrackCtrl){.running=1,.line.pure=(speed==TRACK_BASE_SPEED_DEFAULT)};
    Track_SetBaseSpeed(speed);
}
void Track_Stop(void)
{
    Track_Init();
    Motor_Stop();
}
void Track_SetBaseSpeed(int32_t speed)
{
    g_track.base_speed = speed < 0 ? 0 : speed > TRACK_BASE_SPEED_DEFAULT ? TRACK_BASE_SPEED_DEFAULT : speed;
}
uint8_t Track_Process(uint8_t mask, uint32_t ticks)
{
    if (!g_track.running || line_step(&g_track.line,mask,g_track.base_speed,ticks))
        return 1; /* caller latches stop before speed PID */
    int32_t turn = (int32_t)g_track.line.turn;
    Motor_SetTargetSpeed(g_track.line.speed-turn,g_track.line.speed+turn);
    return 0;
}
