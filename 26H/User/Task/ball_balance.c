#include "ball_balance.h"
#include "k230_uart.h"
#include "step_motor.h"
#include "calibration.h"

extern StepMotor g_step_motor;
static BallLoop loop;
static volatile float display_angle, display_x;
static volatile float target, feed;
static volatile uint8_t paused = 1;
static uint32_t frame, demo_start;
static volatile uint8_t demo_fault;
static uint8_t unsafe_ticks;
uint8_t BallBalance_DemoFault(void) { return demo_fault; }
volatile uint32_t ball_tx_busy, ball_tx_ok;

void BallBalance_Init(float x)
{
    target = 10.f*Calibration_PixelToCm(x);
    g_step_motor.speed = BAL_MOTOR_SPEED;
    g_step_motor.acc = BAL_MOTOR_ACC;
}

/* TIM1 is the sole position command producer. No polling, even on UART busy.
 * The next tick retries the newest absolute setpoint, not an old delta. */
void BallBalance_Tick(void)
{
    if (paused) return;
    K230TrackData f = K230_Snapshot();
    uint32_t now = HAL_GetTick();
    if (frame != f.seq) {
        frame = f.seq;
        if (f.x <= 800 && now - f.stamp < BAL_TIMEOUT_MS)
            observe(&loop, 10.f*Calibration_PixelToCm(f.x), f.stamp);
    }
#ifdef DESK_SAFE
    loop.angle = control(&loop, now, target, feed);
    extern volatile float desk_velocity;
    desk_velocity = loop.v;
#else
    float previous = loop.angle;
    if (loop.demo && !demo_fault) {
        const float travel_limit=loop.demo==2 ? 128.f : loop.demo==1 ? 60.f : 75.f;
        /* On the end stop the centroid can briefly disappear. control()
         * levels at 150 ms; only stationary F3 allows a short reacquisition. */
        if (now-(loop.stamp ? loop.stamp : demo_start)>=
            (loop.demo==2 && !loop.moving ? 450u : BAL_TIMEOUT_MS))
            demo_fault=1;
        else if (loop.valid && (loop.x>travel_limit || loop.x< -travel_limit || loop.v>110 || loop.v< -110)) {
            if (++unsafe_ticks>=5) demo_fault=2;
        } else unsafe_ticks=0;
    }
    /* Latch until operator exits. No automatic restart on reacquisition. */
    float angle = demo_fault ? previous+bound(BAL_LEVEL-previous,.5625f)
                             : control(&loop, now, target, feed);
    loop.angle=angle;
    if (StepMotor_SetAngle(&g_step_motor, angle)) ++ball_tx_ok;
    else {
        loop.angle = previous;
        ++ball_tx_busy;
    }
#endif
    display_x = Calibration_CmToPixel(loop.x*.1f);
    display_angle = loop.angle;
}

void BallBalance_Pause(void)
{
    paused = 1;
    feed = 0;
    loop.valid = 0;
}
static void BallBalance_ResumeMode(uint8_t demo);
void BallBalance_Resume(void) { BallBalance_ResumeMode(0); }
void BallBalance_ResumeStraight(void) { BallBalance_ResumeMode(2); }
void BallBalance_ResumeDemo(void) { BallBalance_ResumeMode(1); }
static void BallBalance_ResumeMode(uint8_t demo)
{
    paused = 1;
    frame = K230_Snapshot().seq;
    loop = (BallLoop){.angle = g_step_motor.now_angle};
    loop.demo=demo;
    demo_start=HAL_GetTick();
    demo_fault=unsafe_ticks=0;
    g_step_motor.speed=demo ? (demo==1 ? 30 : 10) : BAL_MOTOR_SPEED;
    g_step_motor.acc=demo ? 0 : BAL_MOTOR_ACC;
    loop.scale = 10.f; /* mm and mm/s; display remains in camera pixels */
    feed = 0;
    paused = 0;
}
uint8_t BallBalance_IsPaused(void) { return paused; }
void BallBalance_SetTarget(float x) { target = 10.f*Calibration_PixelToCm(x); }
void BallBalance_SetFeedforward(float delta) { feed = delta; }
void BallBalance_Tune(Tune settings) { loop.tune=settings; }
void BallBalance_SetStraightMoving(uint8_t moving)
{
    straight_motion(&loop,moving);
}
void BallBalance_Trace(BallBalanceTrace *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    out->x_mm = loop.x;
    out->v_mm = loop.v;
    out->target_mm = target;
    out->angle = loop.angle;
    out->feed = feed;
    __set_PRIMASK(mask);
}
float BallBalance_GetAngle(void) { return display_angle; }
float BallBalance_GetFilteredX(void) { return display_x; }
int32_t BallBalance_GetError(void) { return (int32_t)(Calibration_CmToPixel(target*.1f) - display_x); }
uint8_t BallBalance_Settled(float tolerance)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    BallLoop s = loop;
    __set_PRIMASK(mask);
    float e = s.x - target;
    return s.valid && HAL_GetTick() - s.stamp < 80 && e >= -tolerance &&
           e <= tolerance && s.v >= -6 && s.v <= 6;
}
