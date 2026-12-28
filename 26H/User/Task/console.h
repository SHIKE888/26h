#pragma once
#include <stdint.h>
#include <string.h>

/* One outstanding request; never queue a start for later execution. */
typedef struct {
    char line[48], pending[48];
    unsigned len;
    uint32_t stamp, received;
    uint8_t bad;
} Console;
static inline void console_byte(Console *c, unsigned ch, uint32_t now)
{
    if (now-c->stamp>500) c->bad=c->len=0;
    c->stamp=now;
    if (ch=='\r' || ch=='\n') {
        c->line[c->len]=0;
        if (!c->bad && !strcmp(c->line,"STOP")) {
            strcpy(c->pending,"STOP");
            c->received=now;
        } else if (!c->pending[0] && (c->bad || c->len)) {
            strcpy(c->pending,c->bad?"?":c->line);
            c->received=now;
        }
        c->len=c->bad=0;
    } else if (ch<32 || ch>126 || c->len>=sizeof c->line-1) c->bad=1;
    else c->line[c->len++]=(char)ch;
}

typedef struct { int kp,kv,ff,slew,bias; } Tune;
#define TUNE_DEFAULT ((Tune){240,105,700,900,0})
static inline int tune_set(Tune *t,const char *s)
{
    int *dst,lo,hi;
    if(!strncmp(s,"KP ",3)){dst=&t->kp;lo=100;hi=400;s+=3;}
    else if(!strncmp(s,"KV ",3)){dst=&t->kv;lo=50;hi=180;s+=3;}
    else if(!strncmp(s,"FF ",3)){dst=&t->ff;lo=0;hi=1200;s+=3;}
    else if(!strncmp(s,"SLEW ",5)){dst=&t->slew;lo=300;hi=1500;s+=5;}
    else if(!strncmp(s,"BIAS ",5)){dst=&t->bias;lo=-500;hi=500;s+=5;}
    else return 0;
    int neg=*s=='-'; if(neg) ++s;
    if(!*s) return 0;
    int v=0;
    for(;*s;s++){
        if(*s<'0'||*s>'9'||v>1500) return 0;
        v=v*10+*s-'0';
    }
    if(neg)v=-v;
    if(v<lo || v>hi)return 0;
    *dst=v;
    return 1;
}
