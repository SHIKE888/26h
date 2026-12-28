/* Replay near-center (+/-50 mm) bench CSV, not a closed-loop plant test. */
#define DESK_SAFE 1
#define BENCH_BALL 1
#include "ball_loop.h"
#include <stdio.h>
#include <math.h>
volatile float bench_shaft_offset;
volatile unsigned bench_active=1;
int main(int argc,char **argv) {
    FILE *f=argc==2?fopen(argv[1],"r"):NULL;
    char line[512]; if(!f || !fgets(line,sizeof line,f)) return 1;
    BallLoop b={.scale=10}; unsigned last=0,n[2]={0};float prev[2]={0},next[2]={0};
    unsigned rows=0,unloaded=0;
    int prior=0,dir[3]={0},changes[3]={0},turns[3]={0},travel[3]={0};
    while(fgets(line,sizeof line,f)) {
        unsigned t,seq,px,age; float x,v,cmd,shaft,target;
        if(sscanf(line,"%u,%u,%u,%u,%f,%f,%f,%f,%f",&t,&seq,&px,&age,&x,&v,&cmd,&shaft,&target)!=9 || px<268 || px>567) return 2;
        if(last!=seq) {
            observe(&b,(px-419.0365f)*50.f/(px<419.0365f?151.3616f:147.9787f),t+100-age);
            last=seq;
        }
        float deg=control(&b,t+100,target,0);
        int step=lroundf(deg/.1125f);
        if(step>prior+5) step=prior+5;
        if(step<prior-5) step=prior-5;
        int k0=(t>=200 && t<1000)?0:(t>=2500 && t<3000)?1:t>=4500?2:-1;
        if(k0>=0 && step!=prior){
            int d=step>prior?1:-1;
            turns[k0]+=dir[k0] && d!=dir[k0];
            dir[k0]=d; changes[k0]++; travel[k0]+=(step-prior)*d;
        }
        if(t>=1200 && t<1500 && step<prior && !unloaded){
            printf("first outbound unload: %u ms (fixed observations)\n",t);
            unloaded=1;
        }
        ++rows;
        prior=step;
        bench_shaft_offset=shaft-BAL_LEVEL;
        if((t>=2500 && t<3000) || t>=4500) {
            int k=t>=4500; ++n[k]; prev[k]+=fabsf(v); next[k]+=fabsf(b.v);
        }
    }
    for(int k=0;k<2;k++) if(n[k]) printf("window %d mean |velocity| mm/s: logged %.3f replay %.3f\n",k,prev[k]/n[k],next[k]/n[k]);
    for(int i=0;i<3;i++) printf("window %d: updates %d reversals %d travel %.3f deg\n",i,changes[i],turns[i],travel[i]*.1125);
    fclose(f); return rows?0:3;
}
