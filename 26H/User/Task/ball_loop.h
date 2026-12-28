#pragma once
#include <stdint.h>
#include "console.h"

/* Motor degrees, pixels and seconds. Confirm polarity at the bench:
 * +1 means positive CW moves the ball toward decreasing camera X. */
#define BAL_SIGN (-1.0f) /* Runs 2/3: negative shaft angle decreases camera X. */
/* Measured shaft ticks: high -9912, level -204, low +6644. Keep
 * clearance from both stops. The separate SWD fixture retains its guard. */
#define BAL_LEVEL (-204.f*360.f/65536.f)
#define BAL_SHAFT_LIMIT_DEG 20
#define BAL_LIMIT_STEPS (BAL_SHAFT_LIMIT_DEG * 3200 / 360)
#define BAL_LIMIT_TICKS (BAL_SHAFT_LIMIT_DEG * 65536 / 360)
#ifdef DESK_SAFE
#define BAL_MAX_STEPS BAL_LIMIT_STEPS
#define BAL_MIN_STEPS (-BAL_LIMIT_STEPS)
#else
#define BAL_MAX_STEPS (30 * 3200 / 360)
#define BAL_MIN_STEPS (-45 * 3200 / 360)
#endif
#define BAL_MAX_DEG (BAL_MAX_STEPS * .1125f)
#define BAL_MIN_DEG (BAL_MIN_STEPS * .1125f)
#define BAL_SLEW 1.5f /* motor degrees / 10 ms */
#define BAL_KP 0.24f
#define BAL_KV 0.105f
#define BAL_TIMEOUT_MS 150u
#define BAL_CTRL_PERIOD_MS 10u
#define BAL_MOTOR_SPEED 120u
#define BAL_MOTOR_ACC 0x80u
/* Longitudinal track: positive camera X toward front, positive shaft lowers front.
 * Modes: 0 feedback only, 1 encoder, 2 planned + encoder. */
#define BAL_FF_MODE 2
#define BAL_FF_GAIN .70f
#define BAL_FF_LIMIT 7.f
#define BAL_FRONT_X 1.f
#define BAL_RAMP_TICKS 172u
#define BAL_ACC_SCALE (3.14159265f*.068f/(500.f*4*28*.01f*.01f))

#if defined(BENCH_BALL) || !defined(DESK_SAFE)
#define BAL_STATIONARY 1
#endif

typedef struct {
    float x, v, angle, interval, scale;
    uint32_t stamp;
    float motor, acc[24]; /* newest first, cm/s^2 */
#ifdef BAL_STATIONARY
    float recent[5];
    unsigned samples, still;
    float anchor, assist, last_target, trim, release_ramp;
    unsigned dwell, unload, quiet;
    float mtrim;
    unsigned mhold;
#endif
    uint8_t valid, demo, moving;
    Tune tune; /* loaded before F3 launch; zero = defaults in host tests */
} BallLoop;

/* Preserve the observer and accepted shaft command through launch and braking.
 * Zero acceleration is also normal during cruise, not a stationary signal. */
static inline void straight_motion(BallLoop *s, uint8_t moving)
{
    if (s->demo!=2 || s->moving==moving) return;
    s->moving=moving;
#ifdef BAL_STATIONARY
    s->trim=s->release_ramp=s->assist=s->mtrim=0;
    s->quiet=s->dwell=s->unload=s->samples=s->still=s->mhold=0;
    s->anchor=s->x;
#endif
}

static inline float bound(float x, float limit)
{
    return x > limit ? limit : x < -limit ? -limit : x;
}

typedef struct {
    float wheel[5], plan[5], estimate, yaw_rate;
} DriveObserver;

static inline float ramp_fraction(uint32_t ticks)
{
    if (ticks >= BAL_RAMP_TICKS) return 1;
    float u = ticks/(float)BAL_RAMP_TICKS;
    return u*u*(3-2*u);
}

/* Least-squares slope of five 10 ms speed samples, newest first. */
static inline float drive_slope(float *h, float sample)
{
    for (int j=4;j>0;--j) h[j]=h[j-1];
    h[0]=sample;
    return (2*(h[0]-h[4])+h[1]-h[3])*(BAL_ACC_SCALE*.1f);
}
/* Rear axle under the -12 cm mark; forward is positive. */
#define BAL_ZERO_MM 120.f
#define BAL_CURVE_FF 1
static inline float curve_accel(DriveObserver *d,float left,float right,float ball_mm)
{
    float omega=(right-left)*(BAL_ACC_SCALE*.01f/.173f);
    d->yaw_rate+=.35f*(bound(omega,2.f)-d->yaw_rate);
    /* Along the beam: -omega^2*x, not the lateral acceleration v*omega. */
    return bound(-d->yaw_rate*d->yaw_rate*(BAL_ZERO_MM+ball_mm)*.001f,.15f);
}
static inline float drive_update(DriveObserver *d, float plan, float left, float right, int mode)
{
    float measured=drive_slope(d->wheel,.5f*(left+right));
    float requested=drive_slope(d->plan,plan);
    float input=mode==1 ? measured : .65f*requested+.35f*measured;
    d->estimate+=.35f*(bound(input,.40f)-d->estimate);
    return mode ? d->estimate : 0;
}

/* Observer state is at the capture time of the last accepted frame.
 * Replay the motor acceleration over [older, newer] ms before this tick. */
static inline void replay(const BallLoop *s, float *x, float *v, int older, int newer)
{
    float scale = s->scale > 0 ? s->scale : 20;
    if (older > 240) older=240;
    while (older > newer) {
        int k = (older - 1) / 10;
        int end = k*10 > newer ? k*10 : newer;
        float dt = (older-end)*.001f;
        float dv = (s->acc[k]*scale - .18f * *v)*dt;
        *x += (*v + .5f*dv)*dt;
        *v += dv;
        older=end;
    }
}
#define BAL_CAMERA_MS 40
static inline void observe(BallLoop *s, float x, uint32_t stamp)
{
    uint32_t ms = stamp - s->stamp;
    if (!s->valid || ms >= BAL_TIMEOUT_MS) {
        s->x=x; s->v=0; s->interval=0;
    } else {
        if (ms < 5) return;
        s->interval += .4f*(ms-s->interval);
        replay(s,&s->x,&s->v,BAL_CAMERA_MS+ms,BAL_CAMERA_MS);
        float residual=x-s->x;
        s->x += .7f*residual;
        float unit=s->scale>0?s->scale:20.f;
        /* Reduce differentiation of sub-mm jitter only at low speed. */
        float beta=(s->v> -unit && s->v<unit && residual>-.06f*unit && residual<.06f*unit) ? .10f : .24f;
        s->v=bound(s->v+beta*residual/(ms*.001f),40.f*unit);
    }
#ifdef BAL_STATIONARY
#ifndef BENCH_BALL
    if (!s->demo || s->moving) { s->stamp=stamp; s->valid=1; return; }
#endif
    /* Shaft rotation is not evidence of rolling through stiction. */
    if(!s->valid || ms>55) s->samples=0;
    for(int i=4;i>0;i--) s->recent[i]=s->recent[i-1];
    s->recent[0]=x;
    if(s->samples<5) ++s->samples;
    float low=x,high=x;
    for(unsigned i=1;i<s->samples;i++) {
        if(s->recent[i]<low) low=s->recent[i];
        if(s->recent[i]>high) high=s->recent[i];
    }
    /* Enter with five quiet frames. Keep a fixed anchor so slow drift
     * cannot follow a moving dead band indefinitely. Units here are mm. */
    if(s->samples<5 || high-low>2.1f ||
       x-s->anchor>1.5f || x-s->anchor< -1.5f) s->still=0;
    if(!s->still && s->samples==5 && high-low<1.8f) {
        s->anchor=(high+low)*.5f;
        s->still=1;
    }
    /* F3: camera centroid shifts with beam tilt. Use the five-frame
     * mean near zero, not a single pixel jump, to detect a stationary ball. */
    if(s->demo==2 && s->samples==5 && high-low<2.1f && low>-4 && high<4 &&
       s->v>-10 && s->v<10 && s->motor-s->trim>-2 && s->motor-s->trim<2) {
        float mean=0;
        for(int i=0;i<5;i++) mean+=s->recent[i]*.2f;
        if(mean>-2 && mean<2) {s->anchor=mean; s->still=1;}
    }
    if(s->still) s->v=0;
#endif
    s->stamp=stamp; s->valid=1;
}
static inline float control(BallLoop *s, uint32_t now, float target, float feed)
{
    uint32_t age=now-s->stamp;
    if (age>=BAL_TIMEOUT_MS) s->valid=0;
    /* Advance from previous accepted command, not the next DMA request. */
    for(int j=23;j>0;j--) s->acc[j]=s->acc[j-1];
#ifdef DESK_SAFE
    /* The virtual angle is never applied. Do not inject fictitious motion. */
    float delta=0.f;
    s->motor=0.f;
#ifdef BAL_STATIONARY
    /* Published by the foreground after a validated, bounded encoder read. */
    extern volatile float bench_shaft_offset;
    s->motor=s->still ? 0.f : bench_shaft_offset;
#endif
#else
    float delta=s->angle-BAL_LEVEL-s->motor;
#endif
    /* Tuned motor model plus rolling inertia, m/s^2 to cm/s^2. */
    s->acc[0]=-2.30f*BAL_SIGN*(s->motor+.15f*delta)-71.43f*BAL_FRONT_X*feed;
    s->motor+=.2875f*delta;
    const Tune tune=s->tune.kp ? s->tune : TUNE_DEFAULT;
    float pk=.001f*tune.kp, vk=.001f*tune.kv;
    float demand=BAL_LEVEL;
#ifdef BAL_STATIONARY
#ifdef BENCH_BALL
    extern volatile unsigned bench_active;
#else
    const unsigned bench_active=s->demo && !s->moving;
    const float bench_shaft_offset=s->motor; /* model, not an encoder reading */
    if (s->demo && s->still) s->acc[0]=0;
#endif
    /* Output-only hold. Four pixels of alternating centroid noise can
     * exceed the rolling detector threshold. Never hide x/v from guards.
     * Use a fixed target band, not a moving average that follows drift. */
    float lo=s->recent[0],hi=lo;
    int up=0,down=0;
    for(unsigned i=1;i<s->samples;i++) {
        float jump=s->recent[i-1]-s->recent[i];
        if(jump>1.f) up=1;
        if(jump< -1.f) down=1;
        if(s->recent[i]<lo) lo=s->recent[i];
        if(s->recent[i]>hi) hi=s->recent[i];
    }
    if(!bench_active || !s->valid || age>=55 || target!=s->last_target ||
       s->samples<5 || lo<target-1.75f || hi>target+1.75f ||
       hi-lo>1.6f || s->v<=-18 || s->v>=18) s->quiet=0;
    else if(up && down && hi-lo<1.45f && s->v>-6 && s->v<6 &&
            bench_shaft_offset>-2.f && bench_shaft_offset<2.f) s->quiet=1;
    /* When consecutive frames reverse inside a narrow band, attenuate
     * low-speed braking without altering the velocity guard. */
    int mixed=0;
    for(unsigned i=2;i<s->samples;i++){
        float a=s->recent[i-2]-s->recent[i-1], b=s->recent[i-1]-s->recent[i];
        if(a*b<-.25f) mixed=1;
    }
#if defined(BENCH_F2) || !defined(DESK_SAFE)
    /* Avoid restarting the breakaway ramp during the timed hold. */
    if(bench_active && s->valid && age<55 && target==s->last_target &&
       s->still && s->samples==5 && lo>target-(s->demo==2?2.f:4.5f) && hi<target+(s->demo==2?2.f:4.5f) &&
       s->v>-6 && s->v<6) s->quiet=1;
#endif
    float direction=target>s->anchor?1.f:-1.f;
    float drive=-BAL_SIGN*direction*bench_shaft_offset;
    /* An initial two-pixel displacement under high torque can precede the
     * five-frame quiet detector releasing. Unload, without changing the
     * observer or the independent velocity guard. Debounce by latching. */
    if(!bench_active || !s->valid || age>=55 || target!=s->last_target || !s->still)
        s->unload=0;
    else if(!s->unload && drive>5.5f && target-s->anchor>5.f &&
            direction*(s->recent[0]-s->anchor)>.55f)
        s->unload=1;
    else if(s->unload && s->unload<9) ++s->unload;
    int unloading=s->unload && s->unload<=8;
#endif
    if(s->valid){
        float x=s->x,v=s->v;
        replay(s,&x,&v,BAL_CAMERA_MS+age,0);
#ifdef BAL_STATIONARY
        /* Ignore quantization while stationary, but never freeze a target step. */
        if(s->still) {x=s->anchor; v=0;}
#endif
        float w=s->interval>42?42/s->interval:1;
        float scale=s->scale>0?s->scale:20;
        float gain=w*20/scale;
        float pos=pk*w*gain*(x-target);
#if defined(BENCH_F2) || !defined(DESK_SAFE)
        /* Bound requested rolling speed on the 100 mm crossing. */
        if (bench_active) {
        float distance=x-target;
        if(distance>8 || distance< -8)
            pos+=.30f*gain*(distance-bound(distance,8.f));
        pos=bound(pos,vk*gain*58.f);
        }
#endif
        float brake=vk*gain*v;
        if (s->moving) {
            /* F3: no stationary breakaway boost. Bound the return speed
             * and soften large velocity spikes before slew saturation. */
            pos=bound(pk*w*gain*(x-target),vk*gain*36.f);
            brake=vk*gain*v;
            float linear=bound(brake,5.f);
            brake=linear+.45f*bound(brake-linear,10.f);
        }
#ifndef DESK_SAFE
        /* Extra braking when returning from positive X: the longer
         * negative shaft stroke allows more speed before the crossing. */
        if (!s->demo && v < -2.f*scale && x>target) brake*=1.10f;
#endif
#ifdef BAL_STATIONARY
        /* Estimate residual forward travel until a loaded shaft reaches
         * level at 5 microsteps/tick. Only trim propulsion, never amplify it. */
        if(bench_active && mixed && s->samples==5 && hi-lo<1.6f && age<55 &&
           x-target<5 && x-target> -5 && v>-10 && v<10 && drive<4 && drive> -4)
            brake*=.30f;
        float speed=direction*v;
        if(bench_active && target>5 && !s->still && drive>5.5f && speed>5 && age<55){
            float dt=bound(drive/56.25f,.16f);
            float coast=speed*dt+23.f*drive*dt*dt/3.f;
            pos+=direction*pk*w*gain*bound(coast,3.f);
        }
#endif
        float fg=s->moving ? .001f*tune.ff : BAL_FF_GAIN;
        float ff=bound(-25.4f*fg*BAL_FRONT_X*feed,BAL_FF_LIMIT);
        if(s->moving) demand+=.01f*tune.bias;
        demand+=BAL_SIGN*(pos+brake+ff);
    }
#ifdef BAL_STATIONARY
    if(s->moving && s->valid) {
        float e=s->x-target;
        float av=s->v<0 ? -s->v : s->v;
        /* Break rail stiction while moving, release as soon as the ball rolls. */
        if(av>25.f) {
            s->mtrim*=.5f;
            s->mhold=0;
        } else if((e>2.f || e< -2.f) && av<12.f) {
            if(s->mtrim && (e>0 ? s->mtrim>0 : s->mtrim<0)) s->mtrim=0;
            if(s->mhold<100) ++s->mhold;
            if(s->mhold>5)
                s->mtrim=bound(s->mtrim+(e>0?-.06f:.06f),4.5f);
        } else {
            s->mhold=0;
            s->mtrim*=.75f;
        }
        demand+=s->mtrim;
    }
#endif
#ifdef BAL_STATIONARY
    if(s->demo==1 && !s->moving) {
        /* F2: velocity-limited point moves with a fast, transient breakaway. */
        float e=s->x-target;
        float av=s->v<0?-s->v:s->v;
        float vd=bound(-2.0f*e,32.f);
        float base=bound(.28f*(vd-s->v),12.f);
        if((e>0 && s->mtrim>0) || (e<0 && s->mtrim<0)) s->mtrim=0;
        if(!s->valid || age>=55) {
            s->mhold=0;
            s->mtrim*=.6f;
        } else if(s->still && (e>5.f || e< -5.f)) {
            if(s->mhold<100) ++s->mhold;
            if(s->mhold>3) s->mtrim=bound(s->mtrim+(e>0?-.35f:.35f),13.f);
        } else {
            s->mhold=0;
            if(!s->still && av>10.f) s->mtrim=0;
            else s->mtrim*=.80f;
        }
        demand=BAL_LEVEL+bound(base+s->mtrim,13.f);
        if(e>-5.f && e<5.f && av<10.f) {
            demand=BAL_LEVEL;
            s->mtrim=0;
            s->mhold=0;
        }
    } else {
    /* Stationary mode: ramp against persistent stiction, never integrate during
     * standby, loss of tracking, or while a moving ball needs braking. */
    float err=target-s->anchor;
    if(!bench_active || !s->valid || age>=55 || target!=s->last_target ||
       s->quiet || unloading || err*s->assist<0) {
        s->assist=0; s->dwell=0;
    } else if(s->still && (err>1.f || err< -1.f)) {
        /* At 100 Hz, build reverse torque faster on long returns only.
         * Inside 2 mm use a small trim, not a full breakaway kick. */
        int fine=err>=-2.f && err<=2.f;
        float rate=fine?.018f:(err< -5.f && s->dwell>=20?0.075f:.045f);
        unsigned wait=fine?20u:(err<5 && err> -5?3u:10u);
        if(s->dwell<wait) ++s->dwell;
        else {
            if(s->dwell<20) ++s->dwell;
            s->assist=bound(s->assist+(err>0?rate:-rate),fine?0.45f:3.f);
        }
    } else {
        s->dwell=0;
        s->assist-=bound(s->assist,.75f);
    }
    s->last_target=target;
    demand-=BAL_SIGN*s->assist;
    if(unloading || s->quiet) demand=BAL_LEVEL;
    /* F3: retain the stationary velocity cap, but never suppress vehicle
     * acceleration compensation when the ball is still on the beam. */
    if(s->demo==2 && s->valid && (unloading || s->quiet))
        demand+=BAL_SIGN*bound(-25.4f*BAL_FF_GAIN*BAL_FRONT_X*feed,BAL_FF_LIMIT);
#ifdef BENCH_F2
    if (bench_active) demand=BAL_LEVEL+bound(demand-BAL_LEVEL,8.f);
#endif
    /* Breakaway torque is local to stationary centering. */
    if(s->demo && !s->moving) {
        float e=s->x-target;
        if(!s->valid) s->trim=s->release_ramp=0;
        else if(age<55 && s->still && e>=-3.f && e<=3.f) {
            /* Unwind before Ready instead of building torque inside tolerance. */
            s->trim=s->release_ramp=s->assist=0;
            s->dwell=0;
            demand=BAL_LEVEL;
        }
        else {
            if(age<55 && e<10 && e> -10 && s->v<25 && s->v> -25) {
                if(e>1 || e< -1) s->trim=bound(s->trim-.006f*e,8.f);
                if(s->samples==5 && hi-lo<3 && e<7 && e> -7) {
                    float mean=0;
                    for(int i=0;i<5;i++) mean+=s->recent[i]*.2f;
                    demand=BAL_LEVEL-.47f*(mean-target)-.09f*s->v;
                    if(mean>target-1.5f && mean<target+1.5f && hi-lo<1.8f)
                        demand=BAL_LEVEL;
                }
            } else {
                s->trim*=.85f;
            }
            /* Extra breakaway effort is transient, not a slope estimate. */
            if(age<55 && s->still && (e>2.2f || e< -2.2f) &&
               e*s->trim<0 && (s->trim<=-7.9f || s->trim>=7.9f))
                s->release_ramp=bound(s->release_ramp+(e>0?-.04f:.04f),10.f);
            else s->release_ramp=0;
            demand+=s->trim+s->release_ramp;
        }
    }
    }
    /* Two microsteps at rest; reject small velocity corrections in motion. */
    float band=s->still?.225f:(bench_active?.3375f:0.f);
    if(s->valid && demand-s->angle<band && demand-s->angle>-band)
        demand=s->angle;
#endif
    float slew=s->moving ? .001f*tune.slew : BAL_SLEW;
    if(!s->moving && s->demo) {
        slew=s->demo==1 ? .002f*tune.slew : .001f*tune.slew;
        if(slew<.40f) slew=.40f;
        if(s->demo==1) {
            if(slew>2.5f) slew=2.5f;
        } else if(slew>.5625f) slew=.5625f;
    }
    s->angle+=bound((demand<BAL_MIN_DEG?BAL_MIN_DEG:demand>BAL_MAX_DEG?BAL_MAX_DEG:demand)-s->angle,slew);
    return s->angle;
}

