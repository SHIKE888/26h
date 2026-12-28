/* gcc -O2 -IUser/Task sim/bench_f2.c -o build/ball/f2sim.exe */
#ifndef FULL_DEMO_SIM
#define DESK_SAFE 1
#define BENCH_BALL 1
#define BENCH_F2 1
#endif
#include "ball_loop.h"
#include "bench_f2.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>
volatile unsigned bench_active=1;
volatile float bench_shaft_offset;
static void trial(float friction,float bias,int lag,float drag,float accel){
    BallLoop b={.scale=10}; BenchF2 f={0};
    #ifdef FULL_DEMO_SIM
    b.demo=1;
    #endif
    float x=0,v=0,shaft=BAL_LEVEL,h[100]={0},peak=0,speed=0;
    int cmd=-7,guard=0;
    bench_shaft_offset=0;
    for(int t=0;t<8000;t++){
        h[t%100]=x;
        if(t%10==0){
            if(t%30==0) observe(&b,roundf((t>=lag?h[(t-lag)%100]:0)*3+.35f*sinf(.013f*t))/3,t+100);
            float a=control(&b,t+100,f2_target(&f),0);
            if(!f2_guard(&f,b.x,b.v)||fabsf(x)>=65){guard=t+1; break;}
            f2_tick(&f,t,b.x,b.v,t+100-b.stamp);
            cmd+=(int)bound(roundf(a/.1125f)-cmd,5);
            assert(cmd<=BAL_MAX_STEPS && cmd>=BAL_MIN_STEPS);
            bench_shaft_offset=shaft-BAL_LEVEL;
        }
        shaft+=bound((cmd*.1125f-shaft)/30,.060f);
        float drive=shaft-BAL_LEVEL-bias;
        if(v==0 && fabsf(drive)<=friction) continue;
        float nv=v+.001f*(accel*(drive-copysignf(drag*friction,v?v:drive))-.18f*v);
        v=v*nv<0?0:nv; x+=v*.001f;
        peak=fmaxf(peak,fabsf(x)); speed=fmaxf(speed,fabsf(v));
    }
    printf("%.1f,%.1f,%d,%.2f,%.0f,%u,%u,%u,%d,%.2f,%.2f,%.2f\n",friction,bias,lag,drag,accel,f.positive,f.negative,f.done,guard,x,peak,speed);
}
int main(void){
    BenchF2 f={0};
    for(int i=0;i<=200;i+=10)f2_tick(&f,i,0,0,0);
    assert(f.positive==200);
    for(int i=210;i<=1200;i+=10)f2_tick(&f,i,50,0,0);
    assert(!f.negative); f2_tick(&f,1210,50,0,80);
    for(int i=1220;i<=2220;i+=10)f2_tick(&f,i,50,0,0);
    assert(f.negative==2220);
    for(int i=2230;i<=2430;i+=10)f2_tick(&f,i,-50,0,0);
    assert(f.done==2430); f2_tick(&f,2440,-42,0,0); assert(!f.done);
    for(int j=1;j<=6;j++)for(int k=-1;k<=1;k++)for(int l=30;l<=50;l+=10)
    for(int d=1;d<=3;d++)for(int m=0;m<3;m++)trial(j,k*.5f,l,.2f*d,17+6*m);
}
