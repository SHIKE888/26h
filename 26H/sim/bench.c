#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "ball_loop.h"

/* Horizontal crank, inclined pushrod, hinge at left. Distances in cm.
 * The camera observes the position with sample-and-hold and pipeline lag. */
static int trial(float ratio, int fps, int lag, float scale, float offset, int motion, int mode)
{
    DriveObserver drive={0};
    float speed=0, pulse=0, prev=0, plan=0, worst=0;
    BallLoop s = {0};
    /* Mode 3: actual F3 controller in mm; plant remains in cm. */
    int f3=mode==3;
    s.scale=f3?10:scale;
    if(f3) { s.demo=2; s.angle=BAL_LEVEL; }
    float x = offset, v = 0, motor = BAL_LEVEL, peak = 0, history[256] = {0};
    int quiet=0, last = 0, next = 0, frame = 0;
    float back=0;
    const float rad = 0.017453293f;
    for (int ms = 0; ms < (f3?8300:6000); ++ms) {
        history[ms % 256] = x;
        if (ms % 10 == 0) {
            if (ms >= next + lag) {
                float pixel=roundf(400 + scale * history[next % 256]);
                observe(&s, f3?(pixel-400)*10/scale:pixel, next + lag);
                next = ++frame * 1000 / fps;
            }
            float previous = s.angle;
            int t=ms/10-30;
            int remain=(f3?745:470)-t;
            if(f3 && (t==0 || remain==0)) straight_motion(&s,t==0);
            plan=motion && t>0 && remain>0 ? motion*roundf(600*ramp_fraction(t<remain?t:remain)) : 0;
            float count=roundf(pulse)-prev;
            prev=roundf(pulse);
            float feed=drive_update(&drive,plan,count,count,mode);
            control(&s, ms, f3?0:400, feed);
            assert(s.angle>=BAL_MIN_DEG-.001f && s.angle<=BAL_MAX_DEG+.001f && fabsf(previous-s.angle) <= BAL_SLEW+0.001f);
        }
        float cmd = roundf(s.angle / 0.1125f) * 0.1125f;
        motor += (cmd - motor) / 30;
        float a = (BAL_LEVEL - motor) * rad;
        /* Photograph-based estimates, not measurements. At level the rod
         * rises 5 cm and leans 2.1 cm right. Positive shaft lowers the left-facing arm.
         * Solve the rod-length constraint with the upper pin on an arc. */
        const float span = 14.8f, crank = span * ratio;
        float dx = 2.1f - crank * (1-cosf(a)), dy = crank*sinf(a);
        float height = dy;
        for (int j=0; j<4; ++j) {
            float lateral = dx + sqrtf(span*span-height*height) - span;
            height = dy + sqrtf(29.41f-lateral*lateral) - 5;
        }
        float ds=(plan-speed)/50; /* 50 ms wheel lag, quantized encoder */
        speed+=ds; pulse+=speed*.1f;
        float chassis=ds*10*BAL_ACC_SCALE;
        v += 0.001f * (-71.43f*chassis*sqrtf(1-height*height/(span*span))-700.7f * height / span - 0.18f*v);
        x += 0.001f * v;
        worst=fmaxf(worst,fabsf(x));
        if (fabsf(x) > .2f || fabsf(v) > .5f) quiet=ms;
        if (v*offset>0) back+=fabsf(v)*.001f;
        if (fabsf(x) > 0.5f) last = ms;
        if (x * offset < 0 && fabsf(x) > peak) peak = fabsf(x);
    }
    if(motion) return (int)roundf(worst*10000);
    printf("%.2f,%d,%d,%.1f,%.1f,%d,%.3f,%.3f,%d,%.3f\n",ratio,fps,lag,scale,offset,last+1,peak,x,quiet+1,back);
    if (ratio==.23f && fps==30 && lag==40 && fabsf(offset)>=5)
        return quiet<2000 && peak<.10f && back<.15f;
    return last < 4500;
}
static int run(float r,int fps,int lag,float scale,float offset)
{
    return trial(r,fps,lag,scale,offset,0,0);
}
#ifdef BAL_STATIONARY
static void check_straight(float sign)
{
    BallLoop b={.demo=2,.scale=10,.valid=1,.stamp=100,.x=sign*2.7f,
        .v=sign,.angle=BAL_LEVEL-sign*9,.motor=-sign*9,.acc={-sign*20},
        .trim=-sign*5,.release_ramp=-sign*4,.assist=-sign*3,
        .samples=5,.still=1,.quiet=1,.unload=1,.dwell=10};
    BallLoop standby=b;
    control(&standby,100,0,0);
    assert(!standby.trim && !standby.release_ramp && !standby.assist);
    straight_motion(&b,1);
    assert(b.valid && b.stamp==100 && b.x==sign*2.7f && b.v==sign);
    assert(b.angle==BAL_LEVEL-sign*9 && b.motor==-sign*9 && b.acc[0]==-sign*20);
    assert(!b.samples && !b.still && !b.quiet && !b.unload && !b.dwell);
    for(unsigned t=100;t<3100;t+=10){
        if(t%30==0) observe(&b,sign*4,t);
        float prev=b.angle;
        control(&b,t,0,t<400?.15f:0);
        assert(fabsf(b.angle-prev)<=.90001f);
        assert(!b.trim && !b.release_ramp && !b.assist && !b.still && !b.samples);
    }
    straight_motion(&b,0);
    observe(&b,sign*4,3100);
    assert(!b.moving && b.samples==1);
    control(&b,3100,0,0);
    assert(sign*b.trim<0);
}
#endif
static void check_console(void)
{
    Console c={0};
    const char *s="STATUS\r\nSTART F1\n";
    while(*s) console_byte(&c,*s++,1);
    assert(!strcmp(c.pending,"STATUS"));
    s="STOP\n";
    while(*s) console_byte(&c,*s++,2);
    assert(!strcmp(c.pending,"STOP"));
    c.pending[0]=0;
    for(int i=0;i<60;i++) console_byte(&c,'X',3);
    s="START F1\n";
    while(*s) console_byte(&c,*s++,4);
    assert(!strcmp(c.pending,"?"));
    c.pending[0]=0;
    console_byte(&c,'S',5);
    s="TART F1\n";
    while(*s) console_byte(&c,*s++,600);
    assert(strcmp(c.pending,"START F1"));
    Tune t=TUNE_DEFAULT;
    assert(tune_set(&t,"BIAS -250") && t.bias==-250);
    assert(tune_set(&t,"FF 0") && t.ff==0);
    assert(!tune_set(&t,"SLEW 1501") && !tune_set(&t,"KV 99a"));
    assert(!tune_set(&t,"KP 99999999999999999") && t.kp==240);
    assert(!tune_set(&t,"KP ") && !tune_set(&t,"BIAS -"));
    BallLoop b={.valid=1,.demo=2,.scale=10,.moving=1,.angle=BAL_LEVEL,.tune=t};
    control(&b,0,0,.2f);
    assert(fabsf(b.angle-BAL_LEVEL+.9f)<.001f);
}
int main(void)
{
    check_console();
#ifdef BAL_STATIONARY
    check_straight(1); check_straight(-1);
#endif
    assert(BAL_LIMIT_STEPS==177 && BAL_LIMIT_TICKS==3640);
#ifdef DESK_SAFE
    assert(BAL_MAX_DEG<=20 && BAL_MIN_DEG>=-20);
#else
    assert(BAL_MIN_STEPS==-400 && BAL_MAX_STEPS==266);
    assert(BAL_MIN_DEG>=-45 && BAL_MAX_DEG<=30 && BAL_MAX_DEG>29.8f);
#endif
    DriveObserver l={0},r={0};
    assert(curve_accel(&l,400,800,-120)==0);
    l=(DriveObserver){0};
    assert(curve_accel(&l,600,600,0)==0);
    float ca=curve_accel(&l,400,800,0);
    assert(ca<0 && fabsf(ca-curve_accel(&r,800,400,0))<1e-6f);
    assert(curve_accel(&l,0,10000,115)>=-.15f);
    BallLoop s = {0};
    observe(&s, 450, 0xfffffff0u);
    observe(&s, 420, 24);
    assert(control(&s,24,400,0)>BAL_LEVEL); /* brake before crossing */
    for (int i=0; i<30; ++i) control(&s,24+10*i,400,0);
    assert(!s.valid && fabsf(s.angle-BAL_LEVEL)<0.001f);
    observe(&s,300,350);
    assert(s.v==0);
    puts("crank_ratio,fps,lag_ms,px_per_cm,start_cm,settle_ms,overshoot_cm,end_cm,quiet_ms,reverse_cm");
    int ok = run(.15f,30,40,15,5);
    ok &= run(.15f,30,40,15,-5);
    ok &= run(.15f,30,40,15,10);
    ok &= run(.15f,30,40,15,-10);
    ok &= run(.10f,25,50,12,5);
    ok &= run(.20f,30,40,18,5);
    ok &= run(.25f,15,90,20,5);
    ok &= run(.23f,30,40,20,5);
    ok &= run(.23f,30,40,20,-5);
    ok &= run(.23f,30,40,20,10);
    ok &= run(.23f,30,40,20,-10);
    ok &= run(.23f,30,70,20,10);
    ok &= run(.23f,30,20,20,-10);
    ok &= run(.23f,30,40,20,1);
    for(int dir=-1;dir<=1;dir+=2){
        int peak[3];
        for(int k=0;k<3;k++) peak[k]=trial(.23f,30,40,20,0,dir,k);
        printf("direction %d peak mm: off %.3f encoder %.3f fused %.3f\n",dir,peak[0]*.001,peak[1]*.001,peak[2]*.001);
        ok &= peak[2]<peak[0] && peak[1]<peak[0];
    }
    for(int dir=-1;dir<=1;dir+=2){
        int peak=trial(.23f,30,40,30,dir*.27f,1,3);
        printf("F3 start %+.1f mm, ideal rolling peak %.3f mm\n",dir*2.7,peak*.001);
        ok &= peak<5000;
    }
    return !ok;
}
