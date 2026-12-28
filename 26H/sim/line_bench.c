#include "../User/Task/ball_loop.h"
#include "../User/Control/track.h"
#include <assert.h>
#include "../User/Control/wheel_pair.h"
#include <stdio.h>
#include <math.h>

/* Compare at cruise. Assumed 15 mm pitch, 18 mm tape, 200 mm lookahead,
 * 173 mm wheel spacing, first-order wheel lag. y is axle offset in mm. */
static float trial(int base,int old,float y,float lag)
{
    LineLoop s={.pure=base==TRACK_BASE_SPEED_DEFAULT};
    float yaw=0, diff=0, prev=0, integral=0, turn=0, total=0;
    const int w[]={-3000,-1500,-1000,-250,250,1000,1500,3000};
    for(int t=1;t<=400;t++) {
        float line=-y-200*yaw;
        int bits=0, sum=0, n=0;
        for(int i=0;i<8;i++) if(fabsf(line-15*(i-3.5f))<=9.f){
            bits|=1<<i; sum+=w[i]; n++;
        }
        if(old){
            if(n){
                float e=sum/n;
                turn=(int)((base==600?.06f:.08f)*e+(base==600?.0005f:.0006f)*integral+(base==600?.8f:1)*(e-prev));
                integral+=e; prev=e;
            }else integral=prev=0;
        }else{
            assert(!line_step(&s,bits,base,t));
            turn=(int)s.turn;
        }
        diff+=(turn-diff)*(1-expf(-10/lag));
        yaw+=2*diff*.0038148f/173;
        y+=base*.0038148f*yaw;
        total+=fabsf(y);
    }
    return total/400;
}

/* 26H topology with 24H dimensions. Axle starts 200 mm behind A on
 * the tangent. A has a centered 50 x 18 mm bar. */
static float distance_mm(float x,float y)
{
    float dx=x<0?x:x>1000?x-1000:0;
    return hypotf(dx,y-400)-400;
}
static int oval(int base,float lag,float response,int offset)
{
    LineLoop s={.pure=base==TRACK_BASE_SPEED_DEFAULT};
    float x=-200,y=8*offset,a=.04f*offset,diff=0,peak=0,travel=0,speed=0;
    float effort=0,peakStep=0;
    WheelPair wheels={0};
    int gates=0; Dock dock={0};
    for(int t=1;t<=3000;t++) {
        float c=cosf(a),sn=sinf(a),u=x+200*c,v=y+200*sn;
        float err=fabsf(distance_mm(u,v));
        peak=fmaxf(peak,err);
        if(gates==0 && u>1000) gates++;
        if(gates==1 && u<1000 && v>600) gates++;
        if(gates==2 && u<0 && v>600) gates++;
        int mask=0;
        for(int i=0;i<8;i++) {
            float r=(i-3.5f)*15,px=u-r*sn,py=v+r*c;
            if(fabsf(distance_mm(px,py))<=9 || (fabsf(px)<=9 && fabsf(py)<=25)) mask|=1<<i;
        }
        if(start_straddle(mask) && travel<65 && t<100) mask=24;
        else if(travel>=LAP_ARM_MM){
            uint8_t sample=mask;
            int stop=dock_step(&dock,travel,&sample,base==TRACK_BASE_SPEED_DEFAULT);
            if(stop){
                float coast=lag*.00038148f,heading=a+2*diff*coast/173;
                float sx=x+speed*coast*c+200*cosf(heading),sz=y+speed*coast*sn+200*sinf(heading);
                if(response)assert(effort/t<55 && peakStep<240);
                if(response)printf("PWM variation %.1f peak %.1f ",effort/t,peakStep);
                printf("oval %d lag %.0f response %.3f start %d sensor centre %.2f %.2f mm peak %.2f time %.2f\n",base,lag,response,offset,sx,sz,peak,t*.01);
                return stop==1 && fabsf(sx)<=9 && fabsf(sz)<=25 && gates==3 && peak<(response?30:15) && t<(base==600?3000:2000);
            }
            mask=sample;
        }
        int plan=lap_speed(travel,base);
        if(base==600) plan=(int)(plan*ramp_fraction(t)+.5f);
        if(travel>=LAP_MAX_MM || line_step(&s,mask,plan,t)) break;
        if(response){
            /* Open-loop plant estimated from round 2 filtered encoder data
             * and the previous PI law. Stress differential gain separately. */
            float before=wheels.steer;
            wheel_step(&wheels,s.speed,(int)s.turn,speed-diff,speed+diff);
            float change=fabsf(wheels.steer-before);
            effort+=change;
            peakStep=fmaxf(peakStep,change);
            assert(fabsf(wheels.steer)<=wheels.pwm && wheels.pwm+fabsf(wheels.steer)<=3400);
            speed+=.066f*(.567f*fmaxf(0,wheels.pwm-370)-speed);
            diff+=.079f*(response*wheels.steer-diff);
        }else{
            speed+=(s.speed-speed)*(1-expf(-10/lag));
            diff+=((int)s.turn-diff)*(1-expf(-10/lag));
        }
        travel+=speed*.0038148f;
        a+=2*diff*.0038148f/173;
        x+=speed*.0038148f*cosf(a);
        y+=speed*.0038148f*sinf(a);
    }
    printf("oval failure %d %.0f peak %.2f\n",base,lag,peak);
    return 0;
}
int main(void)
{
    /* Quantised arc, then straight exit. Mirror for either direction. */
    for(int sign=-1;sign<=1;sign+=2){
        LineLoop arc={.pure=1};
        const int masks[]={4,12,8,12};
        for(int k=0;k<120;k++){
            int m=masks[(k/10)%4];
            assert(!line_step(&arc,sign<0?m:(m==4?32:m==12?48:16),760,k+1));
            if(k>=20) assert(sign*arc.turn>120 && sign*arc.turn<260);
        }
        for(int k=0;k<25;k++)assert(!line_step(&arc,24,760,121+k));
        assert(fabsf(arc.turn)<5);
    }
    /* Stop 10 mm before A with a small yaw leaves a gap inside the black
     * group; both lateral signs are accepted only in the start window. */
    assert(start_straddle(0x14) && start_straddle(0x28) && start_straddle(0x2c));
    assert(start_straddle(0x1c) && start_straddle(0x3c));
    assert(!start_straddle(0x0c) && !start_straddle(0x18) && !start_straddle(0) && !start_straddle(0xff));
    assert(return_ready(1,1325.f) && return_ready(1,1230.f) && return_ready(1,1400.f));
    assert(!return_ready(0,1325.f) && !return_ready(1,1229.f) && !return_ready(1,1401.f));
    /* Replay the measured low-side stripe, then traverse 17 mm total. */
    Dock stop={0};
    for(int mm=0;mm<=17;mm++){
        uint8_t sample=mm<2?0x0e:0x06;
        assert(dock_step(&stop,4440.f+mm,&sample,1)==(mm==17));
        if(mm<17)assert(sample==0x0c);
    }
    for(int mask=0;mask<256;mask++){
        LineLoop s={0};
        int n=0;
        for(int i=0;i<8;i++) n+=(mask>>i)&1;
        assert(line_step(&s,mask,600,101)==(n>=3 && n<=5));
    }
    LineLoop s={0};
    assert(!line_step(&s,0,600,1) && !s.speed);
    assert(!line_step(&s,1,600,2) && s.turn<0);
    for(int i=1;i<LINE_LOSS_TICKS;i++) assert(!line_step(&s,0,600,i));
    assert(line_step(&s,0,600,20));
    s=(LineLoop){0};
    assert(!line_step(&s,8,600,1));
    for(int i=0;i<8;i++) assert(!line_step(&s,0,600,2+i));
    int slow=s.speed;
    assert(slow<600 && !line_step(&s,16,600,10) && s.rate==0 && s.speed<=slow+6);
    s=(LineLoop){0};
    assert(!line_step(&s,128,0,1) && s.turn==0);
    float mm=0;
    for(unsigned t=1;t<STRAIGHT_TICKS;t++) {
        unsigned left=STRAIGHT_TICKS-t;
        mm+=roundf(600*ramp_fraction(t<left?t:left))*.0038148f;
    }
    printf("F3 commanded distance %.1f mm\n",mm);
    assert(mm>1300 && mm<1320);
    StraightEntry entry={0};
    for(int k=1;k<=1300;k++) straight_update(&entry,k,1,0,24);
    assert(!straight_passed(&entry,1300));
    entry=(StraightEntry){0};
    for(int k=1;k<=1300;k++) {
        straight_update(&entry,k,1,k>1050?.4f:0,k>1050?48:24);
        if(k<=1200) assert(!straight_passed(&entry,k));
    }
    assert(straight_passed(&entry,1300));
    entry=(StraightEntry){0};
    for(int k=1;k<=1300;k++) straight_update(&entry,k,1,k>1050?-.4f:0,k>1050?12:24);
    assert(straight_passed(&entry,1300));
    int ok=1;
    for(int b=600;b<=TRACK_BASE_SPEED_DEFAULT;b+=TRACK_BASE_SPEED_DEFAULT-600)for(int lag=30;lag<=70;lag+=20){
        float old=0, now=0;
        for(int y=-30;y<=30;y+=10) if(y){
            old+=trial(b,1,y,lag)/6; now+=trial(b,0,y,lag)/6;
        }
        printf("base %d lag %d ms: mean abs offset mm %.2f -> %.2f\n",b,lag,old,now);
        ok &= now<old;
        ok &= oval(b,lag,0,0);
    }
    for(int l=27;l<=39;l+=6) for(int start=-1;start<=1;start++)
        ok &= oval(TRACK_BASE_SPEED_DEFAULT,50,l*.01f,start);
    return !ok;
}

