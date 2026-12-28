/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "rtc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "OLED.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "track.h"
#include "trace.h"
#include "key.h"
#include "step_motor.h"
#include "k230_uart.h"
#include "ball_balance.h"
#include "calibration.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ============================== 功能模式 ================================= */
typedef enum
{
    MODE_TRACK_PURE = 0, /* F1: 纯循迹 (开机默认) */
    MODE_BALL_DEMO,      /* F2: 平衡球自主演示 */
    MODE_DUAL_8S,        /* F3: 双控 8s  */
    MODE_DUAL_30S,       /* F4: 双控 30s */
    MODE_DUAL_CUSTOM,    /* F5: 自定义平衡目标 */
    MODE_COUNT           /* 模式总数 */
} FuncMode;

static char *g_mode_names[MODE_COUNT] = {
    "TRACK", "BALL", "DUAL8", "DUAL30", "CUSTOM"};

/* 简易绝对值 */
#define ABSF(x) ((x) < 0.0f ? -(x) : (x))

/* ============================== 运行状态 ================================= */
typedef enum
{
    STATE_IDLE = 0,    /* 空闲 (显示当前模式和提示) */
    STATE_RUNNING,     /* 运行中 (循迹和/或平衡) */
    STATE_HOLD,
    STATE_ESTOP,       /* 急停 */
    STATE_CALIBRATION, /* 视觉标定 */
    STATE_ZERO_SET,    /* 步进电机零点设置 */
    STATE_CUSTOM_SAMP, /* F5: 采样目标坐标 */
} RunState;

/* ============================== 全局状态变量 ============================= */
static volatile RunState g_state = STATE_IDLE;
static volatile FuncMode g_mode = MODE_TRACK_PURE; /* 开机默认纯循迹 */
static volatile uint8_t g_trace_status = 0;
static volatile uint32_t g_run_ticks = 0; /* 10ms 运行计时 */
static volatile uint32_t g_run_limit = 0; /* 运行时限 (10ms 单位, 0=无限制) */
static uint32_t g_oled_tick = 0;
static uint8_t g_step_motor_enabled = 1; /* 步进电机使能标志 */



/* 缓启动 */
static DriveObserver drive;
static volatile uint8_t park_request;

/* F5 自定义目标 */
static float g_custom_target_x = 400.0f; /* F5 采样目标 */
static uint8_t g_custom_sampling = 0;    /* 采样进行中 */
static uint8_t g_custom_sample_cnt = 0;  /* 采样计数 */
static float g_custom_sample_sum = 0.0f;
static uint32_t g_custom_sample_tick = 0;

static volatile BallDemoPhase g_ball_demo_phase;
static uint32_t custom_seq;
static volatile uint16_t stable_ticks;
static float travel_mm;
static StraightEntry entry;
static Dock dock;
static volatile uint8_t ready_ticks;
static uint8_t launched, blind_ticks;
static uint32_t moving_ticks;
static volatile uint8_t late;
static volatile uint8_t straight_end;
static Tune tuning={240,105,700,900,0};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* F3 standby: only TIM1 drives the beam. No pending start request. */
static uint8_t f3_ready(void)
{
    float offset=BallBalance_GetAngle()-BAL_LEVEL;
    return !BallBalance_IsPaused() && !BallBalance_DemoFault() &&
           offset>=-2.f && offset<=2.f && BallBalance_Settled(3.f);
}

static void prepare_f3(void)
{
    BallBalance_Pause();
    ready_ticks=0;
    g_run_ticks=0;
    if (!Calibration_IsValid() || !StepMotor_EnsureEnabled(&g_step_motor)) return;
    BallBalance_SetTarget(g_cal_data.n0);
    BallBalance_ResumeStraight();
}

static void select_mode(FuncMode mode)
{
    BallBalance_Pause();
    g_mode=mode;
    g_oled_tick=0;
    if (mode==MODE_DUAL_8S) prepare_f3();
    else StepMotor_Home(&g_step_motor);
}

static void begin_run_from(float distance)
{
    travel_mm=distance;
    entry=(StraightEntry){0};
    dock=(Dock){0};
    ready_ticks=late=blind_ticks=straight_end=0;
    launched=(g_mode==MODE_DUAL_8S);
    moving_ticks=stable_ticks=g_run_ticks=0;
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    if (launched) { BallBalance_Tune(tuning); BallBalance_SetStraightMoving(1); }
    g_state=STATE_RUNNING;
    __set_PRIMASK(mask);
}

static void finish_run(uint8_t failed)
{
    Track_Stop();
    Motor_EmergencyBrake(500);
    BallBalance_SetFeedforward(0);
    if (g_mode==MODE_DUAL_8S) BallBalance_SetStraightMoving(0);
    late=failed;
    g_state=STATE_HOLD; /* Keep ball feedback running, never auto-home. */
}

#ifndef DESK_SAFE
#include "remote.inc"
#endif

static void demo_tick(void)
{
    float tol=10.f*BAL_DEMO_TOLERANCE;
    if (!BallBalance_Settled(tol)) stable_ticks=0;
    else ++stable_ticks;
    if (g_ball_demo_phase==BAL_DEMO_CENTER && stable_ticks>=21) {
        BallBalance_SetTarget(g_cal_data.n1);
        g_ball_demo_phase=BAL_DEMO_TO_POS;
        stable_ticks=0;
    } else if (g_ball_demo_phase==BAL_DEMO_TO_POS && stable_ticks>=101) {
        BallBalance_SetTarget(g_cal_data.n2);
        g_ball_demo_phase=BAL_DEMO_TO_NEG;
        stable_ticks=0;
    } else if (g_ball_demo_phase==BAL_DEMO_TO_NEG && stable_ticks>=21) {
        late=g_run_ticks>800;
        g_state=STATE_HOLD;
    }
    if (g_run_ticks>=800 && g_state==STATE_RUNNING) late=1;
}

/**
 * @brief TIM1 周期中断回调 (10ms)
 * @note  PSC=99, ARR=9999 → 100MHz/100/10000 = 10ms
 */
#ifdef DESK_SAFE
volatile float desk_velocity;
volatile int32_t desk[12];
#if defined(BENCH_ENABLE_ONLY) || defined(BENCH_JOG) || defined(BENCH_BALL)
/* SWD one shot: key, phase, enable TX, enable reply, disable TX, disable reply */
volatile uint32_t bench_test[6];
static void bench_cmd(unsigned on, unsigned slot)
{
    uint8_t tx[]={STEP_MOTOR_DEFAULT_ADDR,0xf3,0xab,on,0,0x6b}, rx[4]={0};
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    bench_test[slot]=HAL_UART_Transmit(&huart6,tx,sizeof tx,20);
    HAL_UART_Receive(&huart6,rx,sizeof rx,50);
    bench_test[slot+1]=((uint32_t)rx[0]<<24)|((uint32_t)rx[1]<<16)|(rx[2]<<8)|rx[3];
}
#ifdef BENCH_BALL
#include "bench_ball.inc"
#elif defined(BENCH_JOG)
/* Five signed shaft readings (65536/rev), four move replies, completed legs. */
volatile int32_t jog_data[10];
static int jog_wait(uint32_t ms)
{
    uint32_t t=HAL_GetTick();
    do {
        if(!desk[1] || desk[2]!=65535 || (uint32_t)desk[3]>80 || desk[5] || desk[6] ||
           HAL_GetTick()-(uint32_t)desk[0]>40) return 0;
        HAL_Delay(5);
    } while(HAL_GetTick()-t<ms);
    return 1;
}
static int jog_read(unsigned i)
{
    uint8_t tx[]={1,0x36,0x6b},r[8];
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    if(HAL_UART_Transmit(&huart6,tx,3,10)!=HAL_OK || HAL_UART_Receive(&huart6,r,8,25)!=HAL_OK ||
       r[0]!=1 || r[1]!=0x36 || r[2]>1 || r[3]!=0 || r[7]!=0x6b) return 0;
    jog_data[i]=(r[2]?-1:1)*((r[4]<<16)|(r[5]<<8)|r[6]);
    return 1;
}
static int jog_once(void)
{
    if(bench_test[2] || bench_test[3]!=0x01f3026b || !jog_wait(350) || !jog_read(0)) return 0;
    for(unsigned i=0;i<4;i++) {
        /* 8/3200 rev = 0.90 deg; 1 rpm, relative, immediate. */
        uint8_t cmd[]={1,0xfd,(i==1 || i==2),0,1,0,0,0,0,8,0,0,0x6b},r[4];
        if(!jog_wait(10)) return 0;
        __HAL_UART_CLEAR_OREFLAG(&huart6);
        if(HAL_UART_Transmit(&huart6,cmd,sizeof cmd,15)!=HAL_OK || HAL_UART_Receive(&huart6,r,4,40)!=HAL_OK) return 0;
        jog_data[5+i]=(r[0]<<24)|(r[1]<<16)|(r[2]<<8)|r[3];
        if(jog_data[5+i]!=0x01fd026b || !jog_wait(i%2?650:1200) || !jog_read(i+1)) return 0;
        int d=jog_data[i+1]-jog_data[0];
        if(d>220 || d< -220 || (i%2 && (d>65 || d< -65)) ||
           (!(i%2) && d<70 && d> -70) || (i==2 && ((d>0)==(jog_data[1]>jog_data[0])))) return 0;
        jog_data[9]=i+1;
    }
    return 1;
}
static void bench_poll(void)
{
    if(bench_test[0]!=0x4a4f4731u || bench_test[1]) return;
    bench_test[0]=0;
    bench_test[1]=1;
    if(!jog_wait(300)) {bench_test[1]=4; return;}
    MX_USART6_UART_Init();
    bench_test[1]=2;
    bench_cmd(1,2);
    int ok=jog_once();
    if(!ok) {
        uint8_t stop[]={1,0xfe,0x98,0,0x6b};
        HAL_UART_Transmit(&huart6,stop,sizeof stop,15);
        HAL_Delay(20);
    }
    bench_cmd(0,4);
    bench_test[1]=(bench_test[4] || bench_test[5]!=0x01f3026b)?6:(ok?3:5);
}
#else
static void bench_poll(void)
{
    if(bench_test[0]!=0x53414645u || bench_test[1]) return;
    bench_test[0]=0;
    bench_test[1]=1;
    for(unsigned i=0;i<20;i++) {
        HAL_Delay(10);
        if(!desk[1] || desk[2]!=65535 || (uint32_t)desk[3]>80 || desk[5] || desk[6]) {
            bench_test[1]=4; return;
        }
    }
    MX_USART6_UART_Init();
    bench_test[1]=2;
    uint32_t start=HAL_GetTick();
    bench_cmd(1,2);
    while(!bench_test[2] && HAL_GetTick()-start<2000 && desk[2]==65535 &&
          (uint32_t)desk[3]<=80 && !desk[5] && !desk[6]) HAL_Delay(5);
    bench_cmd(0,4);
    bench_test[1]=3;
}
#endif
#endif
#endif
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM1)
        return;
#ifndef DESK_SAFE
    log_capture();
#endif
    /* 编码器更新 */
    Encoder_Update(10);
    /* Keep telemetry live even when braking bypasses the speed PID. */
    g_speed_snapshot_a = Encoder_GetSpeedA();
    g_speed_snapshot_b = Encoder_GetSpeedB();

    g_trace_status = Trace_ReadAll();
#ifdef DESK_SAFE
    float acc = bound(drive_update(&drive, 0, g_encoder_A.speed_raw, g_encoder_B.speed_raw, 1), .4f);
    BallBalance_SetFeedforward(acc);
    BallBalance_Tick();
    K230TrackData cam = K230_Snapshot();
    desk[0] = HAL_GetTick();
    desk[1] = cam.seq;
    desk[2] = cam.x;
    desk[3] = desk[0] - cam.stamp;
    desk[4] = g_trace_status;
    desk[5] = Encoder_GetPulseA();
    desk[6] = Encoder_GetPulseB();
    desk[7] = BallBalance_GetFilteredX()*100;
    desk[8] = desk_velocity*100;
    desk[9] = acc*10000;
    desk[10] = BallBalance_GetAngle()*100;
    desk[11] = Calibration_IsValid();
#else
    if (g_state == STATE_RUNNING) {
        ++g_run_ticks;
        if (g_mode==MODE_BALL_DEMO) {
            BallBalance_Tick();
            if (BallBalance_DemoFault()) { late=1; g_state=STATE_HOLD; }
            else demo_tick();
            return;
        }
        if (g_run_ticks>=g_run_limit) {
            finish_run(1);
            return;
        }
        if (!launched && g_mode>=MODE_DUAL_8S) {
            BallBalance_Tick();
            if (BallBalance_Settled(3.f)) ++ready_ticks;
            else ready_ticks=0;
            if (ready_ticks>=16) launched=1;
            return;
        }
        if (g_mode==MODE_DUAL_8S && BallBalance_DemoFault()) { finish_run(1); return; }
        if (g_mode>=MODE_DUAL_8S) {
            K230TrackData f=K230_Snapshot();
            if (f.x<=800 && HAL_GetTick()-f.stamp<100) blind_ticks=0;
            else if (++blind_ticks>=15) {
                finish_run(1);
                return;
            }
        }
        ++moving_ticks;
        travel_mm+=(g_encoder_A.speed_raw+g_encoder_B.speed_raw)*.001907396f;
        uint8_t mask=g_trace_status;
        int straight=g_mode==MODE_DUAL_8S;
        if (straight) {
            /* F3: require the rear axle beyond B and measured curve entry. */
            straight_update(&entry,travel_mm,
                (g_encoder_A.speed_raw+g_encoder_B.speed_raw)*.001907396f,
                (g_encoder_B.speed_raw-g_encoder_A.speed_raw)*.003814792f,mask);
            if (moving_ticks>=STRAIGHT_TICKS || travel_mm>=1380) {
                straight_end=1;
                finish_run(!straight_passed(&entry,travel_mm));
                return;
            }
        } else if (travel_mm>=LAP_MAX_MM) {
            finish_run(1); /* missed bar */
            return;
        }
        if (start_straddle(mask) && travel_mm<65 && moving_ticks<110) {
            mask=0x18; /* straddling the start bar */
        } else if (!straight && travel_mm>=LAP_ARM_MM) {
            int stop=dock_step(&dock,travel_mm,&mask,g_mode==MODE_TRACK_PURE);
            if(stop){finish_run(stop<0);return;}
        }
        int cruise=g_mode==MODE_TRACK_PURE ? TRACK_BASE_SPEED_DEFAULT : TRACK_BASE_SPEED_DUAL;
        int base=straight ? cruise : lap_speed(travel_mm,cruise);
        if (g_mode>=MODE_DUAL_8S) {
            uint32_t ticks=moving_ticks;
            if (straight && STRAIGHT_TICKS-ticks<ticks) ticks=STRAIGHT_TICKS-ticks;
            base=(int)(base*ramp_fraction(ticks)+.5f);
        }
        Track_SetBaseSpeed(base);
        if (Track_Process(mask,moving_ticks))
        {
            Track_Stop();
            Motor_EmergencyBrake(500);
            if (g_mode >= MODE_DUAL_8S)
            {
                BallBalance_Pause();
                park_request = 1;
            }
            g_state = STATE_ESTOP;
            return;
        }
        if (g_mode >= MODE_DUAL_8S)
        {
            float plan = .5f*(g_target_speed_a + g_target_speed_b);
            float acc=drive_update(&drive, plan,
                g_encoder_A.speed_raw, g_encoder_B.speed_raw, BAL_FF_MODE);
#if BAL_CURVE_FF && BAL_FF_MODE
            float span=g_cal_data.n1-g_cal_data.n2;
            if(span>=80.f || span<=-80.f) {
                float ball_mm=bound(10.f*Calibration_PixelToCm(BallBalance_GetFilteredX()),115.f);
                acc+=curve_accel(&drive,g_encoder_A.speed_raw,g_encoder_B.speed_raw,ball_mm);
            }
#endif
            BallBalance_SetFeedforward(bound(acc,.4f));
        }

        if (g_mode==MODE_TRACK_PURE || straight) Motor_PairUpdate();
        else Motor_SpeedControl_Update();
    }

    /* 滚球平衡控制 */
    BallBalance_Tick();
    if (g_state==STATE_IDLE && g_mode==MODE_DUAL_8S) {
        if (!f3_ready()) ready_ticks=0;
        else if (ready_ticks<16) ++ready_ticks;
    }
#endif
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_I2C1_Init();
    MX_RTC_Init();
    MX_TIM1_Init();
    MX_USART1_UART_Init();
#ifdef DESK_SAFE
    /* Lock wheel PWM low; hold stepper TX at UART idle without enabling USART6. */
    GPIO_InitTypeDef out = {.Pin = GPIO_PIN_15 | GPIO_PIN_11, .Mode = GPIO_MODE_OUTPUT_PP};
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOA, &out);
    out.Pin = GPIO_PIN_3;
    HAL_GPIO_WritePin(GPIOB, out.Pin, GPIO_PIN_RESET);
    HAL_GPIO_Init(GPIOB, &out);
#else
    MX_TIM2_Init();
#endif
    MX_TIM3_Init();
    MX_TIM4_Init();
#ifdef DESK_SAFE
    Trace_Init();
    Encoder_Init();
    Calibration_Init();
    K230_UART_Init();
    BallBalance_Init(Calibration_IsValid() ? g_cal_data.n0 : 400.f);
    BallBalance_Resume();
    OLED_Init();
    if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK) Error_Handler();
    for (;;) {
        char msg[22];
        OLED_BeginFrame();
#if defined(BENCH_ENABLE_ONLY) || defined(BENCH_JOG) || defined(BENCH_BALL)
        bench_poll();
        snprintf(msg,sizeof msg,"STEP TEST phase %lu",(unsigned long)bench_test[1]);
        OLED_ShowString(0,0,msg,12,0);
#else
        OLED_ShowString(0,0,"DESK SAFE / NO DRIVE",12,0);
#endif
        snprintf(msg,sizeof msg,"Cam %ld age %ld",(long)desk[2],(long)desk[3]);
        OLED_ShowString(0,2,msg,12,0);
        snprintf(msg,sizeof msg,"Line %02X Cal %d",(unsigned)desk[4],(int)desk[11]);
        OLED_ShowString(0,3,msg,12,0);
        snprintf(msg,sizeof msg,"A%ld B%ld",(long)desk[5],(long)desk[6]);
        OLED_ShowString(0,4,msg,12,0);
        snprintf(msg,sizeof msg,"Sim deg x100: %ld",(long)desk[10]);
        OLED_ShowString(0,6,msg,12,0);
        OLED_EndFrame();
        HAL_Delay(100);
    }
#else
    MX_USART2_UART_Init();
    MX_USART6_UART_Init();
    /* USER CODE BEGIN 2 */
    /* ---- 用户模块初始化 ---- */
    OLED_Init();
    OLED_BeginFrame();
    OLED_ShowString(0, 0, "26H Boot...", 12, 0);
    OLED_EndFrame();

    Trace_Init();
    Motor_Init();
    Encoder_Init();
    Key_Init();
    Track_Init();
    Motor_SpeedControl_Init();

    /* ---- 张大头步进电机初始化 (USART6, 地址=0x01) ---- */
    StepMotor_Init(&g_step_motor,
                   STEP_MOTOR_DEFAULT_ADDR,
                   STEP_MOTOR_DEFAULT_SPEED,
                   STEP_MOTOR_DEFAULT_ACC);
    HAL_Delay(100);
    StepMotor_EnableClosedLoop(&g_step_motor);
    HAL_Delay(100);
    if (StepMotor_EnsureEnabled(&g_step_motor)) StepMotor_Home(&g_step_motor);

    OLED_BeginFrame();
    OLED_ShowString(0, 0, "Press KEY", 12, 0);
    OLED_ShowString(0, 1, "to START", 12, 0);
    OLED_EndFrame();

    /* ---- K230 视觉模块 UART 接收 ---- */
    K230_UART_Init();

    /* ---- 钢球平衡控制器初始化 (目标 X=400) ---- */
    BallBalance_Init(400.0f);

    /* ---- 标定数据加载 (开机从 Flash 读取) ---- */
    Calibration_Init();

    /* 启动 TIM1 周期中断 (10ms, 需 CubeMX 中 TIM1 ARR=9999) */
    HAL_TIM_Base_Start_IT(&htim1);
    HAL_UART_Receive_IT(&huart2,&rx2,1);
    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
        if (park_request) {
            park_request = 0;
            StepMotor_Home(&g_step_motor);
            g_oled_tick = 0;
        }

        /* ---- 按键扫描 ---- */
        uint8_t key = Key_Scan();
        uint8_t key_l = KeyL_Scan();
        uint8_t key_r = KeyR_Scan();
        int remote_key=remote_poll(&key,&key_l,&key_r);

        /* ================================================================ *
         *  全局: 长按 KEY 急停 (所有运行态 + 采样态)
         * ================================================================ */
        if (key == KEY_EVENT_LONG &&
            (g_state == STATE_RUNNING || g_state == STATE_CUSTOM_SAMP || g_state == STATE_HOLD ||
             (g_state==STATE_IDLE && g_mode==MODE_DUAL_8S && !BallBalance_IsPaused())))
        {
            g_state = STATE_IDLE;
            Track_Stop();
            Motor_SpeedControl_Init();
            BallBalance_Pause();
            StepMotor_Home(&g_step_motor);
            g_ball_demo_phase = BAL_DEMO_IDLE;
            g_custom_sampling = 0;
            g_state = STATE_IDLE;
            g_oled_tick = 0;
        }

        /* ================================================================ *
         *  状态机
         * ================================================================ */
        switch (g_state)
        {
        /* ---- IDLE: 模式切换 + 启动 ---- */
        case STATE_IDLE:
            if (key == KEY_EVENT_SHORT)
            {
                /* 根据当前模式启动 */
                g_run_ticks = 0;
                if (g_mode!=MODE_TRACK_PURE && g_mode!=MODE_DUAL_8S && !StepMotor_EnsureEnabled(&g_step_motor)) {
                    g_state=STATE_ESTOP;
                    goto skip_run_set;
                }
                switch (g_mode)
                {
                case MODE_TRACK_PURE:
                    /* F1: 纯循迹 */
                    Track_Start(TRACK_BASE_SPEED_DEFAULT);
                    Motor_SpeedControl_Init();
                    BallBalance_Pause();
                    g_run_limit = 2000;
                    break;

                case MODE_BALL_DEMO:
                    if (!Calibration_IsValid()) goto skip_run_set;
                    BallBalance_Tune(tuning);
                    BallBalance_SetTarget(g_cal_data.n0);
                    BallBalance_ResumeDemo();
                    g_ball_demo_phase = BAL_DEMO_CENTER;
                    g_run_limit = DUAL_TIMEOUT_8S;
                    break;

                case MODE_DUAL_8S:
                    /* A retry after a stop or driver fault only re-arms the beam. */
                    if (BallBalance_IsPaused() || BallBalance_DemoFault()) {
                        prepare_f3();
                        goto skip_run_set;
                    }
                    if (ready_ticks<16 || !f3_ready()) goto skip_run_set;
                    drive = (DriveObserver){0};
                    Track_Start(TRACK_BASE_SPEED_DUAL);
                    Motor_SpeedControl_Init();
                    g_run_limit = DUAL_TIMEOUT_8S;
                    break;

                case MODE_DUAL_30S:
                    /* F4: 双控 30s */
                    if (!Calibration_IsValid()) goto skip_run_set;
                    BallBalance_SetTarget(g_cal_data.n0);
                    BallBalance_Resume();
                    drive = (DriveObserver){0};
                    Track_Start(TRACK_BASE_SPEED_DUAL);
                    Motor_SpeedControl_Init();
                    g_run_limit = DUAL_TIMEOUT_30S;
                    break;

                case MODE_DUAL_CUSTOM:
                    /* F5: KEY第一次 → 提示放球 */
                    if (!g_custom_sampling)
                    {
                        BallBalance_Pause();
                        custom_seq = K230_Snapshot().seq;
                        g_custom_sampling = 1;
                        g_custom_sample_cnt = 0;
                        g_custom_sample_sum = 0.0f;
                        g_custom_sample_tick = 0;
                        g_state = STATE_CUSTOM_SAMP;
                        g_oled_tick = 0;
                        goto skip_run_set;
                    }
                    break;

                default:
                    break;
                }
                begin_run_from(0);
            skip_run_set:
                g_oled_tick = 0;
            }
            else if (key_l == KEY_EVENT_SHORT || key_r == KEY_EVENT_SHORT)
            {
                int delta=key_l==KEY_EVENT_SHORT ? MODE_COUNT-1 : 1;
                select_mode((FuncMode)(((int)g_mode+delta)%MODE_COUNT));
            }
            else if (key_l == KEY_EVENT_LONG)
            {
                g_state = STATE_CALIBRATION;
                BallBalance_Pause();
                park_request = 0;
                StepMotor_Home(&g_step_motor);
                Calibration_Enter();
                g_oled_tick = 0;
            }
            else if (key_r == KEY_EVENT_LONG)
            {
                BallBalance_Pause();
                g_state = STATE_ZERO_SET;
                park_request = 0;
                StepMotor_Stop(&g_step_motor);
                HAL_Delay(100);
                StepMotor_Enable(&g_step_motor, 0);
                g_step_motor_enabled = 0;
                g_oled_tick = 0;
            }
            break;

        /* ---- RUNNING: 循迹 | 平衡演示 | 双控 ---- */
        case STATE_RUNNING:
            break;
        case STATE_HOLD:
            if (!Motor_BrakeUpdate() && key==KEY_EVENT_SHORT) {
                if (g_mode==MODE_DUAL_8S) {
                    ready_ticks=0;
                    g_run_ticks=0;
                } else {
                    BallBalance_Pause();
                    if (g_mode!=MODE_TRACK_PURE) StepMotor_Home(&g_step_motor);
                }
                g_state=STATE_IDLE;
            }
            break;

        case STATE_ESTOP:
            if (!Motor_BrakeUpdate() && key == KEY_EVENT_SHORT)
            {
                g_state = STATE_IDLE;
            }
            break;

        /* ---- 视觉标定 ---- */
        case STATE_CALIBRATION:
        {
            uint8_t cal_ret = Calibration_Process(key, key_l);
            if (cal_ret != 0)
            {
                if (!g_step_motor_enabled)
                {
                    g_step_motor_enabled = 1;
                    StepMotor_Enable(&g_step_motor, 1);
                }
                g_state = STATE_IDLE;
                if (g_mode==MODE_DUAL_8S) prepare_f3();
                g_oled_tick = 0;
                if (cal_ret == 1)
                {
                    OLED_BeginFrame();
                    OLED_ShowString(0, 0, "Cal Saved!", 12, 0);
                    OLED_EndFrame();
                    HAL_Delay(800);
                }
                g_oled_tick = 0;
            }
            break;
        }

        /* ---- 零点设置 ---- */
        case STATE_ZERO_SET:
        {
            if (key == KEY_EVENT_SHORT)
            {
                StepMotor_ZeroPosition(&g_step_motor);
                StepMotor_Enable(&g_step_motor, 1);
                g_step_motor_enabled = 1;
                g_state = STATE_IDLE;
                if (g_mode==MODE_DUAL_8S) prepare_f3();
                if (g_mode!=MODE_DUAL_8S) StepMotor_Home(&g_step_motor);
                g_oled_tick = 0;
            }
            else if (key_r == KEY_EVENT_LONG)
            {
                StepMotor_Enable(&g_step_motor, 1);
                g_step_motor_enabled = 1;
                g_state = STATE_IDLE;
                if (g_mode==MODE_DUAL_8S) prepare_f3();
                g_oled_tick = 0;
            }
            break;
        }

        /* ---- F5: 自定义目标采样 ---- */
        case STATE_CUSTOM_SAMP:
        {
            if (key == KEY_EVENT_SHORT && !g_custom_sampling)
            {
                /* 开始采样 */
                g_custom_sampling = 1;
                g_custom_sample_cnt = 0;
                g_custom_sample_sum = 0.0f;
                g_custom_sample_tick = 0;
            }
            if (g_custom_sampling)
            {
                uint32_t now = HAL_GetTick();
                if (g_custom_sample_cnt < BAL_CUSTOM_SAMPLE_COUNT)
                {
                    if (now - g_custom_sample_tick >= BAL_CUSTOM_SAMPLE_MS)
                    {
                        g_custom_sample_tick = now;
                        K230TrackData sample = K230_Snapshot();
                        if (sample.seq != custom_seq && sample.x <= 800 && now - sample.stamp < 100)
                        {
                            custom_seq = sample.seq;
                            g_custom_sample_sum += sample.x;
                            g_custom_sample_cnt++;
                        }
                    }
                }
                else
                {
                    /* 采样完成 → 启动双控 */
                    g_custom_target_x = g_custom_sample_sum / (float)BAL_CUSTOM_SAMPLE_COUNT;
                    if (!StepMotor_EnsureEnabled(&g_step_motor)) {
                        g_custom_sampling=0;
                        g_state=STATE_ESTOP;
                        break;
                    }
                    BallBalance_SetTarget(g_custom_target_x);
                    BallBalance_Resume();
                    drive = (DriveObserver){0};
                    Track_Start(TRACK_BASE_SPEED_DUAL);
                    Motor_SpeedControl_Init();
                    g_run_ticks = 0;
                    g_run_limit = DUAL_TIMEOUT_30S;
                    g_custom_sampling = 0;
                    begin_run_from(0);
                    g_oled_tick = 0;
                }
            }
            break;
        }
        } /* end switch */
        if(remote_key) status_reply();

        /* ================================================================ *
         *  OLED 显示 (每 100ms 刷新, 保证流畅)
         * ================================================================ */
        if (HAL_GetTick() - g_oled_tick > 100)
        {
            g_oled_tick = HAL_GetTick();
            OLED_BeginFrame();
            char buf[22];

            /* ---- 标定模式独立显示 ---- */
            if (g_state == STATE_CALIBRATION)
            {
                CalStep cs = Calibration_GetStep();
                uint8_t prog = Calibration_GetSampleProgress();
                switch (cs)
                {
                case CAL_STEP_CENTER:
                    OLED_ShowString(15, 0, "Step 1/3", 12, 0);
                    OLED_ShowString(0, 2, "Place at 0cm", 12, 0);
                    snprintf(buf, sizeof(buf), "Samp %d/%d", prog, CAL_SAMPLE_COUNT);
                    OLED_ShowString(0, 5, (prog > 0) ? buf : "Press KEY", 12, 0);
                    break;
                case CAL_STEP_PLUS:
                    OLED_ShowString(15, 0, "Step 2/3", 12, 0);
                    OLED_ShowString(0, 2, "Place +5cm", 12, 0);
                    snprintf(buf, sizeof(buf), "Samp %d/%d", prog, CAL_SAMPLE_COUNT);
                    OLED_ShowString(0, 5, (prog > 0) ? buf : "Press KEY", 12, 0);
                    break;
                case CAL_STEP_MINUS:
                    OLED_ShowString(15, 0, "Step 3/3", 12, 0);
                    OLED_ShowString(0, 2, "Place -5cm", 12, 0);
                    snprintf(buf, sizeof(buf), "Samp %d/%d", prog, CAL_SAMPLE_COUNT);
                    OLED_ShowString(0, 5, (prog > 0) ? buf : "Press KEY", 12, 0);
                    break;
                case CAL_STEP_RESULT:
                    OLED_ShowString(15, 0, "Cal Done!", 12, 0);
                    snprintf(buf, sizeof(buf), "N0:%.0f N1:%.0f", Calibration_GetResult(0), Calibration_GetResult(1));
                    OLED_ShowString(0, 2, buf, 12, 0);
                    snprintf(buf, sizeof(buf), "N2:%.0f", Calibration_GetResult(2));
                    OLED_ShowString(0, 4, buf, 12, 0);
                    break;
                default:
                    break;
                }
            }
            /* ---- 零点设置独立显示 ---- */
            else if (g_state == STATE_ZERO_SET)
            {
                OLED_ShowString(15, 0, "Zero Set", 12, 0);
                OLED_ShowString(0, 2, "Motor OFF", 12, 0);
                OLED_ShowString(0, 3, "Adjust angle", 12, 0);
                OLED_ShowString(0, 5, "KEY:Set Zero", 12, 0);
                OLED_ShowString(0, 6, "KEY_R:Quit", 12, 0);
            }
            /* ---- F5 采样态显示 ---- */
            else if (g_state == STATE_CUSTOM_SAMP)
            {
                OLED_ShowString(15, 0, "CUSTOM", 12, 0);
                OLED_ShowString(0, 2, "Place Ball", 12, 0);
                OLED_ShowString(0, 3, "then press KEY", 12, 0);
                snprintf(buf, sizeof(buf), "Samp %d/%d", g_custom_sample_cnt, BAL_CUSTOM_SAMPLE_COUNT);
                OLED_ShowString(0, 5, buf, 12, 0);
            }
            /* ---- IDLE/IDLE 模式切换显示 ---- */
            else if (g_state == STATE_IDLE)
            {
                /* 第0行: 模式名 */
                snprintf(buf, sizeof(buf), "F%d: %s", (int)g_mode + 1, g_mode_names[g_mode]);
                OLED_ShowString(0, 0, buf, 12, 0);

                /* 第2行: 操作提示 */
                const char *hint="KEY:Start";
                if (g_mode==MODE_DUAL_8S)
                    hint=!Calibration_IsValid()?"Calibrate L!":(BallBalance_IsPaused() || BallBalance_DemoFault())?"KEY:Re-arm":
                         ready_ticks>=16?"Ready KEY:Go":"Centering...";
                OLED_ShowString(0, 2, (char *)hint, 12, 0);
                OLED_ShowString(0, 3, "L/R:Chg Mode", 12, 0);

                /* 第5-6行: 参数提示 */
                switch (g_mode)
                {
                case MODE_TRACK_PURE:
                    OLED_ShowString(0, 5, "Pure Track", 12, 0);
                    OLED_ShowString(0, 6, "No Ball Bal", 12, 0);
                    break;
                case MODE_BALL_DEMO:
                    OLED_ShowString(0, 5, "Ball Demo", 12, 0);
                    OLED_ShowString(0, 6, Calibration_IsValid() ? "Auto +-5cm" : "Calibrate L!", 12, 0);
                    break;
                case MODE_DUAL_8S:
                    OLED_ShowString(0, 5, "Track+Bal 8s", 12, 0);
                    snprintf(buf,sizeof(buf),"Err:%ld px",(long)BallBalance_GetError());
                    OLED_ShowString(0, 6, buf, 12, 0);
                    break;
                case MODE_DUAL_30S:
                    OLED_ShowString(0, 5, "Track+Bal 30s", 12, 0);
                    OLED_ShowString(0, 6, "Ball PD", 12, 0);
                    break;
                case MODE_DUAL_CUSTOM:
                    OLED_ShowString(0, 5, "Custom Tgt", 12, 0);
                    OLED_ShowString(0, 6, "Place+Sample", 12, 0);
                    break;
                default:
                    break;
                }
            }
            /* ---- 运行态显示 ---- */
            else
            {
                /* 第0行: 8路循迹 + 模式 + 状态 */
                OLED_ShowNum(0, 0, (g_trace_status >> 7) & 1, 1, 12, 0);
                OLED_ShowNum(6, 0, (g_trace_status >> 6) & 1, 1, 12, 0);
                OLED_ShowNum(12, 0, (g_trace_status >> 5) & 1, 1, 12, 0);
                OLED_ShowNum(18, 0, (g_trace_status >> 4) & 1, 1, 12, 0);
                OLED_ShowNum(24, 0, (g_trace_status >> 3) & 1, 1, 12, 0);
                OLED_ShowNum(30, 0, (g_trace_status >> 2) & 1, 1, 12, 0);
                OLED_ShowNum(36, 0, (g_trace_status >> 1) & 1, 1, 12, 0);
                OLED_ShowNum(42, 0, (g_trace_status >> 0) & 1, 1, 12, 0);

                char *mode_str = g_mode_names[g_mode];
                OLED_ShowString(50, 0, mode_str, 12, 0);
                const char *sts = late && (g_state==STATE_HOLD || g_state==STATE_RUNNING) ? "ERR" : g_state==STATE_HOLD ? "END" : (g_state == STATE_RUNNING) ? "RUN" : (g_state == STATE_ESTOP) ? "STP"
                                                                                                : "   ";
                OLED_ShowString(100, 0, (char *)sts, 12, 0);

                /* 第1-2行: 运行时间 */
                {
                    uint32_t ds = g_run_ticks;
                    uint32_t sec = ds / 100;
                    uint32_t ds10 = ds % 100;
                    OLED_ShowNum(0, 1, sec, 3, 16, 0);
                    OLED_ShowChar(24, 1, '.', 16, 0);
                    OLED_ShowNum(32, 1, ds10, 2, 16, 0);
                    OLED_ShowChar(48, 1, 's', 16, 0);
                }

                /* 第3-4行: 电机状态 */
                if (g_mode != MODE_BALL_DEMO)
                {
                    snprintf(buf, sizeof(buf), "L:%+05d/%+06d", (int)g_target_speed_a, (int)g_speed_snapshot_a);
                    OLED_ShowString(0, 3, buf, 12, 0);
                    snprintf(buf, sizeof(buf), "R:%+05d/%+06d", (int)g_target_speed_b, (int)g_speed_snapshot_b);
                    OLED_ShowString(0, 4, buf, 12, 0);
                }
                else {
                    uint8_t fault=BallBalance_DemoFault();
                    const char *phase=g_ball_demo_phase==BAL_DEMO_CENTER ? "0" :
                        g_ball_demo_phase==BAL_DEMO_TO_POS ? "+5" : "-5";
                    snprintf(buf,sizeof buf,"Goal:%s Hold:%03u",phase,(unsigned)stable_ticks);
                    OLED_ShowString(0,3,buf,12,0);
                    OLED_ShowString(0,4,fault==1 ? "CAM LOST" : fault==2 ? "RANGE/SPEED" :
                        late ? "OVER 8s" : "",12,0);
                }

                /* 第5行: 误差/速度 */
                snprintf(buf, sizeof(buf), "E%+05d/%+05d BS%04d",
                         (int)(g_target_speed_a - g_speed_snapshot_a),
                         (int)(g_target_speed_b - g_speed_snapshot_b),
                         (int)g_track.base_speed);
                OLED_ShowString(0, 5, buf, 12, 0);

                /* 第6-7行: 平衡球状态 (F2-F5) */
                if (g_mode >= MODE_BALL_DEMO)
                {
                    float angle = BallBalance_GetAngle();
                    int32_t err = BallBalance_GetError();
                    float fx = BallBalance_GetFilteredX();
                    snprintf(buf, sizeof(buf), "Bal E%+05ld A%+.0f", (long)err, (double)angle);
                    OLED_ShowString(0, 6, buf, 12, 0);
                    K230TrackData view = K230_Snapshot();
                    if (view.x <= 800 && HAL_GetTick() - view.stamp < BAL_TIMEOUT_MS)
                        snprintf(buf, sizeof(buf), "X%3u T%3u F%3.0f", view.x, view.target, (double)fx);
                    else
                        snprintf(buf, sizeof(buf), "X--- T%3u F%3.0f", view.target, (double)fx);
                    OLED_ShowString(0, 7, buf, 12, 0);
                }
            }
            OLED_EndFrame();
        }
        /* USER CODE END 3 */
    }
#endif
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Configure the main internal regulator output voltage
     */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI | RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.LSIState = RCC_LSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 12;
    RCC_OscInitStruct.PLL.PLLN = 96;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1)
    {
    }
    /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
