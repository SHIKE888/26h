#pragma once
/* F1 only, 10 ms. Encoder counts/tick in, TIM2 counts out. */
typedef struct { float ramp, mean, diff, trim, bias, pwm, steer; } WheelPair;
static inline float wheel_bound(float x,float m){return x>m?m:x<-m?-m:x;}
static inline void wheel_step(WheelPair *w,float base,float turn,float a,float b)
{
    if(base<=0){*w=(WheelPair){0};return;}
    w->mean+=.5f*(.5f*(a+b)-w->mean);
    w->diff+=.6f*(.5f*(b-a)-w->diff);
    w->ramp+=wheel_bound(base-w->ramp,30);
    turn=wheel_bound(turn,.65f*w->ramp);
    float e=w->ramp-w->mean, d=turn-w->diff;
    float drive=350+1.7f*w->ramp+1.2f*e+w->trim;
    w->pwm=drive<0?0:drive>2400?2400:drive;
    if((drive<2400 || e<0) && (drive>0 || e>0))w->trim=wheel_bound(w->trim+.045f*e,500);
    /* No reverse drive: preserve common thrust and limit both channels. */
    float room=w->pwm<1700?w->pwm:3400-w->pwm;
    float steer=2.6f*turn+3.f*d+w->bias;
    w->steer=wheel_bound(steer,room);
    if((steer<room || d<0) && (steer>-room || d>0))w->bias=wheel_bound(.995f*w->bias+.025f*d,220);
}
