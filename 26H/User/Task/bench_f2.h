#pragma once
#include <stdint.h>
/* Stationary one-shot test. Units mm, mm/s, ms. Zero timestamp means pending. */
typedef struct { uint32_t phase, since, positive, negative, done; } BenchF2;
static inline float f2_target(const BenchF2 *f){
    return !f->phase?0.f:f->phase==1?50.f:-50.f;
}
static inline int f2_guard(const BenchF2 *f,float x,float v){
    if(v>80 || v< -80 || x>65 || x< -65 || (x>55 && v>18) || (x< -55 && v< -18)) return 0;
    if(!f->phase && (x>12 || x< -12)) return 0;
    return f->phase!=1 || x>=-6;
}
static inline void f2_tick(BenchF2 *f,uint32_t ms,float x,float v,uint32_t age){
    float e=x-f2_target(f);
    if(age>=60 || e>5 || e< -5 || v>6 || v< -6){
        f->since=0; f->done=0; return;
    }
    if(!f->since) f->since=ms+1;
    if(ms+1-f->since<(f->phase==1?1000u:200u)) return;
    if(f->phase==2){if(!f->done) f->done=ms; return;}
    if(!f->phase) f->positive=ms; else f->negative=ms;
    ++f->phase; f->since=0;
}
