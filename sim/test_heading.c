// Checks that a hands-off take-off keeps the nose pointing the same way, for 200 random drones of each kind.
#define main engine_main
#include "../game/engine.c"
#undef main
int main(void){ int bad=0; for(int tri=0;tri<2;tri++){ double a[200],b[200]; int n=0; for(int i=0;i<200;i++){ W.t=0;W.k=0;W.crashes=0;W.tb=-9;W.cb=0;memset(W.cur,0,sizeof W.cur); for(int j=0;j<4;j++)W.plug[j]=j<(tri?3:4); W.tail=tri; build(tri,9000+i); double t0=-1,y1=0; while(W.t<20){ W.last=W.t; W.cb=(W.f.phase==FC_READY&&W.k%400<200); step(); if(t0<0&&W.f.airborne)t0=W.t; if(t0>0&&W.t>t0+3&&!y1)y1=W.yaw/D2R; if(t0>0&&W.t>t0+13)break; } a[n]=fabs(y1); b[n++]=fabs(remainder(W.yaw/D2R-y1,360)); }
 qsort(a,n,8,cmp);qsort(b,n,8,cmp); printf("%d motors: turned during take-off median %.0f deg, worst 5%% %.0f, max %.0f | further turn in the next 10 s median %.1f, worst 5%% %.1f\n",tri?3:4,a[n/2],a[(int)(n*.95)],a[n-1],b[n/2],b[(int)(n*.95)]); if(a[n-1]>10)bad=1; } return bad; }
