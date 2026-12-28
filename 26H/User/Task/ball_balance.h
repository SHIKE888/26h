#pragma once
#include "ball_loop.h"
uint8_t BallBalance_Settled(float tolerance);
/* F2 目标与容差 */
#define BAL_DEMO_TOLERANCE 0.5f   /* 到达容差 (cm) */

/* ---- F5 自定义目标采样 ---- */
#define BAL_CUSTOM_SAMPLE_COUNT 10 /* 采样次数 */
#define BAL_CUSTOM_SAMPLE_MS 50    /* 采样间隔 (ms) */

/* ---- F2 自主演示阶段 ---- */
typedef enum
{
    BAL_DEMO_IDLE = 0, /* 等待启动 */
    BAL_DEMO_CENTER,
    BAL_DEMO_TO_POS,   /* 移向 +5cm */
    BAL_DEMO_TO_NEG,   /* 移向 -5cm */
} BallDemoPhase;

/* ---- 初始化 ---- */
void BallBalance_Init(float target_x);

/* ---- 动态设置目标位置 ---- */
void BallBalance_SetTarget(float target_x);

/* ---- 纵向加速度 (m/s²，车头方向为正) ---- */
void BallBalance_SetFeedforward(float accel);

/* ---- 主控制循环 (在 TIM1 10ms 回调中调用) ---- */
void BallBalance_Tick(void);

/* ---- 暂停/恢复平衡控制 ---- */
void BallBalance_Pause(void);
void BallBalance_Resume(void);
void BallBalance_ResumeDemo(void);
void BallBalance_ResumeStraight(void);
void BallBalance_Tune(Tune settings);
void BallBalance_SetStraightMoving(uint8_t moving);
uint8_t BallBalance_DemoFault(void);
uint8_t BallBalance_IsPaused(void);

/* ---- 获取当前状态 (供 OLED 显示) ---- */
float BallBalance_GetAngle(void);
float BallBalance_GetFilteredX(void);
int32_t BallBalance_GetError(void);
extern volatile uint32_t ball_tx_ok, ball_tx_busy;

/* ---- 串口日志快照: 滤波球位/速度/目标/前馈 ---- */
typedef struct {
    float x_mm, v_mm, target_mm, angle, feed;
} BallBalanceTrace;
void BallBalance_Trace(BallBalanceTrace *out);
