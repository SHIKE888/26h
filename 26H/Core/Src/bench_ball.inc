/* Foreground only. TIM1 runs the passive observer; never drives either axle. */
#ifdef BENCH_F2
#include "bench_f2.h"
#define BENCH_ROWS 800
#define BENCH_KEY 0x46323032u
#define BENCH_RANGE 65
volatile BenchF2 f2_status;
#else
#define BENCH_ROWS 500
#define BENCH_KEY 0x42414c41u
#define BENCH_RANGE 40
#endif
volatile int32_t bench_log[BENCH_ROWS][8]; /* ms, seq, px, age, x um, v um/s, command steps, shaft ticks */
volatile uint32_t bench_count;
volatile unsigned bench_active;
volatile int32_t guard_trip[3]; /* ms, filtered um, velocity um/s */
volatile float bench_shaft_offset;
volatile int32_t shaft_diag[2]; /* 1 TX, 2 RX, 3 framing, 4 format, 5 limit; raw ticks */
static int ball_io(uint8_t *tx,int n,uint8_t *rx,int len)
{
    __HAL_UART_CLEAR_OREFLAG(&huart6);
    int fault=HAL_UART_Transmit(&huart6,tx,n,4)!=HAL_OK ? 1 :
        HAL_UART_Receive(&huart6,rx,len,4)!=HAL_OK ? 2 :
        (rx[0]!=1 || rx[1]!=tx[1] || rx[len-1]!=0x6b) ? 3 : 0;
    if(tx[1]==0x36) shaft_diag[0]=fault;
    return !fault;
}
static int shaft(int *raw)
{
    uint8_t q[]={1,0x36,0x6b},r[8];
    if(!ball_io(q,3,r,8)) return 0;
    if(r[2]>1 || r[3] || r[4]) {shaft_diag[0]=4;return 0;}
    *raw=(r[2]?-1:1)*(r[5]*256+r[6]);
    shaft_diag[1]=*raw;
    if(*raw< -BAL_LIMIT_TICKS || *raw>BAL_LIMIT_TICKS) {shaft_diag[0]=5;return 0;}
    return 1;
}
/* Latch the first failed check before stop/disable and later camera frames.
 * Bits: calibration, wheel A/B, stale tick, no frame, invalid pixel,
 * stale camera, position, command limit, missed control deadline. */
volatile int32_t bench_fault[10];
static int ball_guard(int start)
{
    uint32_t mask=__get_PRIMASK();
    __disable_irq();
    K230TrackData c=K230_Snapshot();
    uint32_t now=HAL_GetTick(), tick_age=now-(uint32_t)desk[0];
    int a=desk[5],b=desk[6],cal=desk[11];
    __set_PRIMASK(mask);
    uint32_t age=now-c.stamp;
    unsigned reason=(!cal?1:0)|(a?2:0)|(b?4:0)|(tick_age>25?8:0)|
        (!c.seq?16:0)|(c.x>800?32:0)|(age>=(start?60u:100u)?64:0);
    if(!reason){
        float x=10*Calibration_PixelToCm(c.x), limit=start?6:BENCH_RANGE;
        if(!(x>-limit && x<limit)) reason=128;
    }
    if(!reason) return 1;
    bench_fault[0]=reason; bench_fault[1]=now; bench_fault[2]=c.seq;
    bench_fault[3]=c.x; bench_fault[4]=age; bench_fault[5]=tick_age;
    bench_fault[6]=a; bench_fault[7]=b; bench_fault[8]=cal; bench_fault[9]=start;
    return 0;
}
static unsigned ball_run(void)
{
    int raw;
    if(bench_test[2] || bench_test[3]!=0x01f3026b) return 7;
    for(int i=0;i<20;i++){ HAL_Delay(5); if(!ball_guard(1)) return 8; }
    if(!shaft(&raw) || raw>540 || raw< -540) return 9;
    bench_active=1;
    int last=raw*3200/65536;
    uint32_t t=HAL_GetTick();
#ifdef BENCH_F2
    BenchF2 f={0};
#endif
    for(int i=0;i<BENCH_ROWS;i++) {
        while(HAL_GetTick()-t<(unsigned)i*10) { if(!ball_guard(0)) return 10; }
        uint32_t ms=HAL_GetTick()-t;
        if(ms>(unsigned)i*10+4){bench_fault[0]=512; bench_fault[1]=ms; return 10;}
        if(!ball_guard(0)) return 10;
        /* The next observer tick picks up the new target. */
#ifndef BENCH_F2
        if(i==100 || i==300) BallBalance_SetTarget(Calibration_CmToPixel(i==100?1.f:0.f));
#endif
        if(!shaft(&raw)) return 11;
        bench_shaft_offset=raw*(360.f/65536.f)-BAL_LEVEL;
        int32_t d[12];
        __disable_irq();
        for(int j=0;j<12;j++) d[j]=desk[j];
        __enable_irq();
        float x=10*Calibration_PixelToCm(d[7]*.01f),v=d[8]*.01f;
#ifdef BENCH_F2
        if(!f2_guard(&f,x,v)){
            guard_trip[0]=ms; guard_trip[1]=x*1000; guard_trip[2]=d[8]*10;
            return 12;
        }
        unsigned phase=f.phase;
        f2_tick(&f,ms,x,v,d[3]);
        f2_status=f;
        if(phase!=f.phase) BallBalance_SetTarget(Calibration_CmToPixel(.1f*f2_target(&f)));
#else
        if((x>12 && v>18) || (x< -12 && v< -18) || v>80 || v< -80) {
            guard_trip[0]=ms; guard_trip[1]=x*1000; guard_trip[2]=d[8]*10;
            return 12;
        }
        if((i>=100 && i<300 && x< -4) || (i>=300 && x>15)) return 15;
#endif
        float deg=d[10]*.01f;
        int cmd=(int)(bound(deg,BAL_MAX_DEG)/.1125f+(deg<0?-.5f:.5f));
        if(cmd>last+5) cmd=last+5;
        if(cmd<last-5) cmd=last-5;
        if(cmd>BAL_LIMIT_STEPS || cmd< -BAL_LIMIT_STEPS){
            bench_fault[0]=256; bench_fault[1]=cmd; return 13;
        }
        if(!ball_guard(0)) return 13;
        volatile int32_t *row=bench_log[i];
        row[0]=ms; row[1]=d[1]; row[2]=d[2]; row[3]=d[3]; row[4]=x*1000; row[5]=d[8]*10; row[6]=cmd; row[7]=raw;
        bench_count=i+1;
        if(cmd!=last || !i){
            uint8_t move[]={1,0xfd,cmd<0,0,10,0,0,0,0,cmd<0?-cmd:cmd,1,0,0x6b},r[4];
            if(!ball_io(move,13,r,4) || r[2]!=2) return 14;
            last=cmd;
        }
    }
#ifdef BENCH_F2
    if(!f.done) return 16; /* timeout, never report an incomplete hold */
#endif
    return 3;
}
#ifdef BENCH_F2
/* Separate one-shot for leveling an empty rail, never seek an end stop.
 * Absolute zero at 1 rpm. Do not arm F2 from this request. */
volatile uint32_t level_status;
static int empty_rail(void)
{
    K230TrackData c=K230_Snapshot();
    uint32_t now=HAL_GetTick();
    return c.seq && c.x==65535 && now-c.stamp<60 && desk[11] &&
           !desk[5] && !desk[6] && now-(uint32_t)desk[0]<25;
}
static void level_once(void)
{
    int raw,initial;
    level_status=1;
    MX_USART6_UART_Init();
    for(int i=0;i<40;i++){
        if(!empty_rail()){level_status=4;return;}
        HAL_Delay(5);
    }
    if(!shaft(&initial) || initial>1456 || initial< -1456 || !empty_rail()){
        level_status=5;return;
    }
    if(initial>=-100 && initial<=100){level_status=3;return;}
    level_status=2;
    bench_cmd(1,2);
    unsigned result=7;
    uint8_t move[]={1,0xfd,0,0,1,0,0,0,0,0,1,0,0x6b},reply[4];
    if(!bench_test[2] && bench_test[3]==0x01f3026b && empty_rail() &&
       shaft(&raw) && raw-initial<100 && raw-initial> -100 && empty_rail() &&
       ball_io(move,13,reply,4) && reply[2]==2){
        uint32_t start=HAL_GetTick();
        unsigned settled=0;
        result=8;
        while(HAL_GetTick()-start<1800){
            if(!empty_rail() || !shaft(&raw)) break;
            int magnitude=raw<0?-raw:raw;
            if(magnitude>(initial<0?-initial:initial)+100 ||
               (initial>0?raw< -100:raw>100)) break;
            settled=magnitude<=60?settled+1:0;
            if(settled>=8){result=3;break;}
            HAL_Delay(8);
        }
    }
    uint8_t stop[]={1,0xfe,0x98,0,0x6b};
    ball_io(stop,5,reply,4);
    HAL_Delay(5);
    bench_cmd(0,4);
    if(bench_test[4] || bench_test[5]!=0x01f3026b) result=6;
    if(result!=3) bench_test[1]=result;
    level_status=result;
}
#endif
static void bench_poll(void)
{
#ifdef BENCH_F2
    if(bench_test[0]==0x4c564c31u && !bench_test[1] && !level_status){
        bench_test[0]=0;
        level_once();
        return;
    }
#endif
    /* Separate read-only request: no enable, zeroing or motion. */
    if(bench_test[0]==0x52454144u && !bench_test[1]) {
        int ticks;
        MX_USART6_UART_Init();
        shaft(&ticks);
        bench_test[0]=0;
        return;
    }
    if(bench_test[0]!=BENCH_KEY || bench_test[1]) return;
    bench_test[0]=0; bench_test[1]=1;
    for(int i=0;i<40;i++) {
        HAL_Delay(5);
        if(!ball_guard(1) || desk[8]>1200 || desk[8]< -1200){bench_test[1]=4;return;}
    }
    MX_USART6_UART_Init();
    int raw;
    if(!shaft(&raw) || raw>540 || raw< -540 || !ball_guard(1)){bench_test[1]=5;return;}
    bench_test[1]=2;
    bench_cmd(1,2);
    unsigned result=ball_run();
    bench_active=0;
    bench_shaft_offset=0;
    BallBalance_SetTarget(Calibration_CmToPixel(0.f));
    uint8_t stop[]={1,0xfe,0x98,0,0x6b},reply[4];
    ball_io(stop,5,reply,4);
    HAL_Delay(5);
    bench_cmd(0,4);
    bench_test[1]=(bench_test[4] || bench_test[5]!=0x01f3026b)?6:result;
}
