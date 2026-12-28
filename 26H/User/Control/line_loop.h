#pragma once
#include <stdint.h>

/* 100 Hz. Error in sensor pitches, output in counts/10 ms per wheel. */
#define LINE_KP 0.24f
#define LINE_KD 1.25f
/* F1: lead the slow differential wheel response even during docking. */
#define LINE_KD_F1 1.6f
#define LINE_LOSS_TICKS 15

typedef struct {
    float position, rate, turn;
    int32_t speed;
    uint8_t missing, valid, pure;
} LineLoop;

static inline float line_clip(float v, float limit)
{
    return v > limit ? limit : v < -limit ? -limit : v;
}

/* Distance along the axle path, not tape length. */
#define LAP_ARM_MM 3700.f
#define LAP_MAX_MM 4650.f
#define STRAIGHT_TICKS 745u
/* Rear axle starts 200 mm behind A. Small-angle cosine projection
 * for the first straight and curve entry only. */
typedef struct { float forward, yaw; uint8_t curve; } StraightEntry;
static inline void straight_update(StraightEntry *s,float mm,float ds,float delta,uint8_t mask)
{
    s->yaw+=delta/173.f;
    float a=s->yaw*s->yaw;
    s->forward+=ds*(1-.5f*a+a*a/24.f);
    if(s->curve<5) {
        int bend=mask==1 || mask==2 || mask==3 || mask==4 || mask==6 || mask==12 || mask==32 || mask==48 || mask==64 || mask==96 || mask==128 || mask==192;
        s->curve=(mm>1020 && bend) ? s->curve+1 : 0;
    }
}
static inline int straight_passed(const StraightEntry *s,float mm)
{
    return mm>=1230 && s->forward>1200 && s->curve>=5 &&
           (s->yaw>.2f || s->yaw<-.2f) && s->yaw<1.5f && s->yaw>-1.5f;
}
static inline int bar_seen(uint8_t mask)
{
    /* 50 mm transverse bar on 15 mm pitch: 3 or 4 adjacent sensors. */
    while(mask && !(mask&1)) mask>>=1;
    return mask==7 || mask==15;
}
/* Normal straight finish while still tracking. FAIL=1 may only mean the
 * curve-entry verdict missed; timeout/blind/line-loss never set this. */
static inline int return_ready(int straight_end,float mm)
{
    return straight_end && mm>=1230.f && mm<=1400.f;
}
/* At rest a few mm before A, the bar and the 18 mm line can leave a gap
 * inside the black group. Only used inside the start window. */
static inline int start_straddle(uint8_t mask)
{
    return bar_seen(mask) || mask==0x14 || mask==0x28 || mask==0x2c;
}
/* A is at the midpoint of sensors 4/5, 200 mm ahead of the axle.
 * On this oval the outer triplet sees the stripe early on the last arc.
 * Calibrated axle travel to centre minus nominal 50 ms braking travel.
 * Returns -1 on stall, 1 on brake, 0 while tracking. */
typedef struct { float edge; uint8_t hits, mask, age; } Dock;
static inline int dock_step(Dock *d, float mm, uint8_t *mask, int fast)
{
    if(d->hits<2){
        if(!bar_seen(*mask)){d->hits=0;return 0;}
        if(!d->hits){d->edge=mm;d->mask=*mask;d->age=0;}
        ++d->hits;
    }
    int arc=d->mask==0x70;
    float advance=arc?(fast?13.f:20.f):(fast?2.f:8.f);
    /* Round 3: 0x0e stopped ~15 mm short. Keep guiding into the arc. */
    int low_arc=fast && d->mask==0x0e;
    if(low_arc) advance=17.f;
    if(++d->age>(fast?25:140) || mm<d->edge-2) return -1;
    if(d->hits==2 && mm-d->edge>=advance) return 1;
    /* Only guide across the ambiguous stripe; preserve lost-line detection. */
    if(*mask && *mask!=255) *mask=low_arc?0x0c:arc?0x60:0x18;
    return 0;
}
static inline int lap_speed(float mm,int cruise)
{
    /* Dual-task laps: slow before the stripe, keep the emergency stop. */
    if(cruise==600){
        if(mm<=3750) return cruise;
        if(mm>=4250) return 65;
        float u=(mm-3750)/500;
        return cruise-(int)((cruise-65)*u*u*(3-2*u));
    }
    if(mm<3800) return cruise;
    if(mm>=4170) return 350;
    float u=(mm-3800)/370;
    return cruise-(int)((cruise-350)*u*u*(3-2*u));
}

/* Returns 1 for a latched stop request. Bit 0 retains the original polarity. */
static inline int line_step(LineLoop *s, uint8_t mask, int base, uint32_t ticks)
{
    int count=0, sum=0, groups=0;
    for (int i=0;i<8;i++) {
        if (!(mask & (1u<<i))) continue;
        count++;
        sum+=2*i-7;
        if (!i || !(mask & (1u<<(i-1)))) groups++;
    }
    if (ticks>100 && count>=3 && count<=5) return 1;
    if (groups!=1 || count>5) {
        /* Do not launch blind. Brief gaps coast down, never hold indefinitely. */
        if (++s->missing>=LINE_LOSS_TICKS) return 1;
        if (s->missing>3) {
            s->speed=s->speed>5 ? s->speed-5 : 0;
            s->turn*=.9f;
        }
        if (s->speed>base) s->speed=base;
        s->turn=line_clip(s->turn,.65f*s->speed);
        return 0;
    }
    float z=.5f*sum/count;
    if (!s->valid || s->missing) {
        s->position=z;
        s->rate=0;
    } else {
        float step=(s->pure?.42f:.55f)*(z-s->position);
        s->position+=step;
        s->rate+=(s->pure?.20f:.28f)*(step-s->rate);
    }
    s->missing=0;
    s->valid=1;
    s->speed=(s->speed && base>s->speed+6) ? s->speed+6 : base;
    base=s->speed;
    /* Scale steering by forward speed: no pivot during the ball ramp. */
    float desired=base*line_clip(LINE_KP*s->position+(s->pure ? LINE_KD_F1 : LINE_KD)*s->rate,.65f);
    /* Smooth quantised steering steps; keep emergency stops outside this filter. */
    float gain=s->pure?.28f:1.f;
    float slew=s->pure?.04f:.065f;
    /* F1 oval: measured steady half-difference ~190/760. Once turning,
     * use a shallow correction around this feedforward at 0.5..1.5 pitches.
     * Release on centre, reversal or large errors; no added filter delay. */
    float sign=s->position<0?-1.f:1.f, mag=sign*s->position;
    if(s->pure && sign*s->turn>.18f*base && mag>=.45f && mag<=1.7f){
        desired=base*(sign*(.25f+.09f*(mag-1.f))+.60f*s->rate);
        slew=.022f;
    }
    s->turn+=line_clip(gain*(desired-s->turn),slew*base);
    s->turn=line_clip(s->turn,.65f*base);
    return 0;
}
