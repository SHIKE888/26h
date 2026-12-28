/* Small-angle bench model. Friction thresholds are hypothetical shaft
 * degrees, not fitted measurements. Run from 26H with gcc -IUser/Task. */
#define DESK_SAFE 1
#define BENCH_BALL 1
#include "ball_loop.h"
#include <math.h>
#include <stdio.h>
#include <assert.h>
#include <stdlib.h>
volatile float bench_shaft_offset;
volatile unsigned bench_active;
static float accel=23,drag=.40f;
static int phase, jitter;
static void trial(float start,float friction,float bias,int lag,int trace,float reverse){
    BallLoop b={.scale=10};
    float x=start,v=0,shaft=BAL_LEVEL,history[100],end[2]={0},peak=0;
    int guard=0; float overshoot=0;
    int release=2000; float origin=0;
    int travel=0, swings=0, extreme=-7, trend=0;
    int cmd=-7,dir=0,rev=0;
    bench_shaft_offset=0;
    for(int t=0;t<5000;t++){
        if(t==3000) origin=x;
        if(t>=3000 && release==2000 && (fabsf(origin)<1 || fabsf(x-origin)>=.8f)) release=t-3000;
        history[t%100]=x;
        if(t%10==0){
            float target=t>=1000 && t<3000?10:0;
            if(t>=lag+phase && (t-lag-phase)%30==0){
                float z=history[(t-lag)%100];
                /* Alternating 4 px detector offset near center (bench 8).
                 * Injection affects camera only, never the actual ball. */
                float px=roundf(z*3+.35f*sinf(.013f*t));
                if(jitter && fabsf(z)<2 && ((t/30)%7==1 || (t/30)%7==3)) px+=4;
                observe(&b,px/3,t+100);
            }
            float a=control(&b,t+100,target,0);
            if((b.x>12 && b.v>18)||(b.x< -12 && b.v< -18)||fabsf(b.v)>80) guard=1;
            if(t>=1000 && t<3000) overshoot=fmaxf(overshoot,x-10);
            int next=cmd+(int)bound(roundf(a/.1125f)-cmd,5);
            assert(abs(next)<=BAL_LIMIT_STEPS);
            if(next!=cmd){int d=next>cmd?1:-1; rev+=dir && d!=dir;dir=d;}
            travel+=abs(next-cmd);
            /* A reversal must retrace at least 1.125 shaft degrees. */
            int excursion=next-extreme;
            if(abs(excursion)>=10 && excursion*trend<=0){
                swings+=trend!=0; trend=excursion>0?1:-1; extreme=next;
            } else if(excursion*trend>0) extreme=next;
            cmd=next;bench_shaft_offset=shaft-BAL_LEVEL;
            if(trace) printf("%d,%d,%.2f,%.2f,%.2f\n",bench_active,t,target,x,shaft);
            peak=fmaxf(peak,fabsf(shaft));
            if((t>=2500 && t<3000)||t>=4500) end[t>=4500]+=fabsf(target-x)/50;
        }
        shaft+=bound((cmd*.1125f-shaft)/30,.060f);
        float drive=shaft-BAL_LEVEL-bias;
        if(v==0 && fabsf(drive)<=(drive<0?reverse:friction)) continue;
        float nv=v+.001f*(accel*(drive-copysignf(drag*friction,v?v:drive))-.18f*v);
        v=v*nv<0?0:nv; x+=v*.001f;
    }
    if(!trace) printf("%u,%.1f,%.1f,%.1f,%d,%.3f,%.3f,%d,%.2f,%d,%.1f,%d,%.3f,%d,%.3f\n",bench_active,start,friction,bias,lag,end[0],end[1],rev,peak,release,reverse,guard,overshoot,swings,travel*.1125);
}
int main(int argc,char **argv){
    for(bench_active=0;bench_active<=1;bench_active++){
        if(argc>1 && argv[1][0]=='t'){trial(5.7f,2.5f,0,40,1,2.5f);continue;}
        if(argc>1 && argv[1][0]=='j'){
            jitter=1;
            for(int j=2;j<=8;j++) for(int l=30;l<=50;l+=10)
            for(phase=0;phase<30;phase+=10) trial(0,j*.5f,0,l,0,j*.5f);
            continue;
        }
        if(argc>1 && argv[1][0]=='b'){
            /* Low rolling drag after breakaway; vary frame phase and inertia.
             * Count guard crossings, continue offline to measure peak excursion. */
            for(int j=9;j<=12;j++) for(int k=1;k<=3;k++)
            for(int l=30;l<=60;l+=10) for(phase=0;phase<30;phase+=10)
            for(int m=0;m<4;m++){
                accel=23+6*m; drag=.10f*k;
                trial(0,j*.5f,0,l,0,6.5f);
            }
            continue;
        }
        /* Stress test: asymmetric breakaway, same rolling resistance. */
        if(argc>1){
            for(int j=2;j<=5;j++) for(int k=-1;k<=1;k++)
            for(int l=30;l<=50;l+=10) for(int r=10;r<=14;r++)
                trial(0,j,k*.5f,l,0,r*.5f);
            continue;
        }
        for(int i=-1;i<=1;i++) for(int j=0;j<=8;j++)
        for(int k=-1;k<=1;k++) for(int l=30;l<=50;l+=10)
            trial(i*5.7f,j*.5f,k*.5f,l,0,j*.5f);
    }
}
