// Live version of the simulator: one drone in a furnished room, in real time, flown by the same flight.c that goes on the chip.
// The flight code only sees noisy sensors and the phone's packets. It never sees the room, the drone's weight or its true position.
//   engine                     reads commands on stdin, writes one JSON line per screen frame
//   engine test <tri> <n>      a scripted pilot flies n random drones round the course as fast as the computer can
#pragma push_macro("main")
#undef main
#define main sim_main
#include "../sim/sim.c"
#pragma pop_macro("main")
#include <fcntl.h>
#include <time.h>
#include <unistd.h>

typedef struct { double a[3], b[3]; const char *k; } box_t;
static const box_t BX[] = {   // the furniture, in metres: x forward, y left, z up
  {{-.6,-2.75,.70},{1.0,-1.85,.75},"wood"}, {{-.54,-2.69,0},{-.48,-2.63,.70},"wood"}, {{.88,-2.69,0},{.94,-2.63,.70},"wood"}, {{-.54,-1.97,0},{-.48,-1.91,.70},"wood"}, {{.88,-1.97,0},{.94,-1.91,.70},"wood"},
  {{-3.2,3.05,0},{-1.0,3.95,.42},"sofa"}, {{-3.2,3.65,.42},{-1.0,3.95,.86},"sofa"}, {{-3.4,3.05,0},{-3.2,3.95,.60},"sofa"}, {{-1.0,3.05,0},{-.8,3.95,.60},"sofa"},
  {{-2.7,1.5,.34},{-1.5,2.1,.39},"wood"}, {{-2.6,1.6,0},{-2.5,2.0,.34},"wood"}, {{-1.7,1.6,0},{-1.6,2.0,.34},"wood"},
  {{4.65,1.0,0},{5,3.2,1.95},"shelf"}, {{4.3,-3.6,.72},{5,-1.4,.77},"wood"}, {{4.35,-3.55,0},{4.95,-3.5,.72},"wood"}, {{4.35,-1.5,0},{4.95,-1.45,.72},"wood"}, {{4.75,-2.95,.87},{4.8,-2.05,1.42},"screen"}, {{4.74,-2.55,.77},{4.82,-2.45,.87},"metal"},
  {{1.8,.8,0},{1.95,4,.9},"wall"}, {{1.8,.8,1.9},{1.95,4,2.8},"wall"}, {{1.8,.8,.9},{1.95,1.55,1.9},"wall"}, {{1.8,2.85,.9},{1.95,4,1.9},"wall"},
  {{3.68,3.48,0},{3.72,3.52,1.45},"metal"}, {{3.5,3.3,1.45},{3.9,3.7,1.75},"shade"}, {{-4.8,3.2,0},{-4.3,3.7,.45},"pot"}, {{-4.7,3.3,.45},{-4.4,3.6,1.3},"plant"} };
#define NB ((int)(sizeof BX/sizeof *BX))
static const double RM[3][2] = {{-5,5},{-4,4},{0,2.8}}, PAD[2] = {-3.8,-2.6};
static const double GT[][4] = { {-2,-2.6,1.0,0}, {.2,-2.3,1.35,0}, {2.7,-2.4,1.0,0}, {3.5,-.4,1.2,90}, {1.875,2.2,1.4,180}, {-.4,1.9,1.0,180}, {-2.1,1.8,1.25,180}, {-3.9,.1,1.0,-90} };
#define NG ((int)(sizeof GT/sizeof *GT))
#define GR .38

static struct { drone_t d; fc_t f; fc_in_t in; fc_out_t out; double q[4],w[3],p[3],v[3],sp[4],servo,wd[3],soc,vb,gb[3],ab[3],bd,pr,vibf,viba,svt,fsc,rsc,fl[2],wf[3],wdl[2][3],t;
  long k; int touch,hit,plug[4],tail,dark,breeze,gate,done,bumps,crashes,flown; double cur[4]; int cb; double last,t0,race,tb,tbad,yaw,tilt; } W;

static double surf(double x, double y, double z) { double h = 0; for (int i = 0; i < NB; i++) if (x>BX[i].a[0]&&x<BX[i].b[0]&&y>BX[i].a[1]&&y<BX[i].b[1]&&BX[i].b[2]<=z+.04&&BX[i].b[2]>h) h = BX[i].b[2]; return h; }
static void place(void) {   // back on the pad with a full battery, as if just switched on
  memset(W.w,0,sizeof W.w); memset(W.v,0,sizeof W.v); memset(W.sp,0,sizeof W.sp); memset(W.wd,0,sizeof W.wd); memset(W.fl,0,sizeof W.fl); memset(W.wf,0,sizeof W.wf); memset(W.wdl,0,sizeof W.wdl);
  memset(&W.out,0,sizeof W.out); memset(&W.in,0,sizeof W.in); W.p[0]=PAD[0]; W.p[1]=PAD[1]; W.p[2]=.02; W.q[0]=1; W.q[1]=W.q[2]=W.q[3]=0; W.servo=W.bd=0; W.soc=1; W.vb=4.15; W.gate=W.done=W.bumps=W.flown=W.hit=0; W.t0=-1; W.race=0; W.tbad=0; fc_init(&W.f); }
static void build(int tri, uint64_t seed) {   // a drone nobody has flown before: random weight, motors, balance and sensor errors
  S = (seed+1)*0x9E3779B97F4A7C15ull+tri*77; for (int i=0;i<9;i++) U(); W.d = rnd(tri); W.d.gust=.15;
  for (int i=0;i<3;i++) { W.gb[i]=R(-1,1)*D2R; W.ab[i]=R(-.2,.2); } W.vibf=R(120,240); W.viba=R(2,8)*D2R; W.pr=R(-50,50); W.svt=R(.03,.06); W.fsc=R(.9,1.1); W.rsc=R(.98,1.02); place(); }

static void step(void) {
  const double dt=.001; drone_t *d=&W.d; double *q=W.q,*w=W.w,*p=W.p,*v=W.v,*sp=W.sp,t=W.t,I=0,F[4]={0}; int n=d->tri?3:4; double wind=W.breeze?1.5:0, gust=W.breeze?.6:.15;
  for (int i=0;i<n;i++) { double duty=W.plug[i]?W.out.motor[i]:0, tgt=duty*W.vb/3.9; sp[i]+=dt/(d->tau*(tgt<sp[i]?1.3:1))*(tgt-sp[i]); F[i]=sp[i]<0?0:d->Tmax*d->mis[i]*(d->curve*sp[i]*sp[i]+(1-d->curve)*sp[i]); I+=duty*sp[i]*(d->Tmax*1000/G)/4.5/3.7*1.1; }
  W.soc=fmax(0,W.soc-I*dt/3600/(d->m*1000*.0045*d->cap)); double ocv=W.soc>.1?3.55+.6*W.soc:3.0+6.1*W.soc; W.vb+=.02*(ocv-I*d->batt_r-.05-W.vb); W.servo+=dt/W.svt*(W.out.servo-W.servo);
  double tx=0,ty=0,tz=0,Fz=0,Fy=0;
  static const double qx[4]={.7071,.7071,-.7071,-.7071},qy[4]={.7071,-.7071,.7071,-.7071},qd[4]={1,-1,-1,1},trx[3]={.5,.5,-1},trY[3]={.866,-.866,0},trd[3]={1,-1,1};
  for (int i=0;i<n;i++) { double x=(d->tri?trx[i]:qx[i])*d->arm-d->cg[0],y=(d->tri?trY[i]:qy[i])*d->arm-d->cg[1],fz=F[i],fy=0,dir=d->tri?trd[i]:qd[i];
    if (d->tri&&i==2) { double a=W.tail?W.servo*30*D2R:0; fz=F[i]*cos(a); fy=-F[i]*sin(a); }
    tx+=y*fz; ty-=x*fz; tz+=dir*d->cq*F[i]+x*fy; Fz+=fz; Fy+=fy; }
  for (int i=0;i<3;i++) W.wd[i]+=dt/.6*(-W.wd[i])+gust*sqrt(2*dt/.6)*N()*(i==2?.4:1);
  double Rm[3][3]={{1-2*(q[2]*q[2]+q[3]*q[3]),2*(q[1]*q[2]-q[0]*q[3]),2*(q[1]*q[3]+q[0]*q[2])},{2*(q[1]*q[2]+q[0]*q[3]),1-2*(q[1]*q[1]+q[3]*q[3]),2*(q[2]*q[3]-q[0]*q[1])},{2*(q[1]*q[3]-q[0]*q[2]),2*(q[2]*q[3]+q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2])}};
  double under=surf(p[0],p[1],p[2]), hg=p[2]-under, air[3]={v[0]-W.wd[0],v[1]-wind*(hg>.3)-W.wd[1],v[2]-W.wd[2]*(hg>.3)}, fw[3], tw[3]={0};
  for (int i=0;i<3;i++) fw[i]=Rm[i][2]*Fz+Rm[i][1]*Fy-d->m*d->drag*air[i];
  tx+=d->I[0]*6*W.wd[1]; ty-=d->I[1]*6*W.wd[0];
  W.touch=0; for (int c=0;c<4;c++) { double bx=qx[c]*d->arm,by=qy[c]*d->arm,bz=-.02,X=p[0]+Rm[0][0]*bx+Rm[0][1]*by+Rm[0][2]*bz,Y=p[1]+Rm[1][0]*bx+Rm[1][1]*by+Rm[1][2]*bz,Z=p[2]+Rm[2][0]*bx+Rm[2][1]*by+Rm[2][2]*bz,h=Z-surf(X,Y,Z);
    if (h<0) { W.touch=1; double kf=d->m*G/4/.002,cf=1.2*sqrt(kf*d->m/4),N0=fmin(fmax(0,-kf*h-cf*(v[2]+w[0]*by-w[1]*bx)),d->m*200); fw[2]+=N0; tx+=by*N0; ty-=bx*N0; for (int i=0;i<2;i++) fw[i]-=N0*.6*tanh(v[i]/.05); tz-=N0*d->arm*.5*tanh(w[2]/.2); } }
  // walls and furniture: soft propeller guards
  double rho=d->arm*1.55; int hit=0;
  for (int i=-6;i<NB;i++) { double nx[3]={0},dep=0;
    if (i<0) { int a=(i+6)/2,s=(i+6)%2; if (a==2&&s==0) continue; double m=a==2?.03:rho; dep=s?p[a]+m-RM[a][1]:RM[a][0]+m-p[a]; nx[a]=s?-1:1; }
    else { const box_t *b=&BX[i]; if (p[2]-.01>b->b[2]||p[2]+.03<b->a[2]) continue; double cx=fmin(fmax(p[0],b->a[0]),b->b[0]),cy=fmin(fmax(p[1],b->a[1]),b->b[1]),dx=p[0]-cx,dy=p[1]-cy,r=hypot(dx,dy);
      if (r>rho) continue; if (r>1e-6) { nx[0]=dx/r; nx[1]=dy/r; dep=rho-r; } else if (p[2]<b->a[2]) { nx[2]=-1; dep=p[2]+.03-b->a[2]; }
      else { double e[4]={p[0]-b->a[0],b->b[0]-p[0],p[1]-b->a[1],b->b[1]-p[1]}; int j=0; for (int k=1;k<4;k++) if (e[k]<e[j]) j=k; nx[j/2]=j%2?1:-1; dep=e[j]+rho; } }
    if (dep<=0) continue; hit=1; double vn=v[0]*nx[0]+v[1]*nx[1]+v[2]*nx[2], Fn=fmin(fmax(0,d->m*(6400*fmin(dep,.05)-50*vn)),d->m*250), r[3]={-nx[0]*rho+Rm[0][2]*.003,-nx[1]*rho+Rm[1][2]*.003,-nx[2]*.03+Rm[2][2]*.003}, fc[3];
    for (int k=0;k<3;k++) fc[k]=nx[k]*Fn-.12*Fn*tanh((v[k]-vn*nx[k])/.2); for (int k=0;k<3;k++) { fw[k]+=fc[k]; tw[k]+=r[(k+1)%3]*fc[(k+2)%3]-r[(k+2)%3]*fc[(k+1)%3]; } }
  if (hit&&t-W.tb>.5&&W.flown) W.bumps++; if (hit) W.tb=t; W.hit=hit;
  tx+=Rm[0][0]*tw[0]+Rm[1][0]*tw[1]+Rm[2][0]*tw[2]; ty+=Rm[0][1]*tw[0]+Rm[1][1]*tw[1]+Rm[2][1]*tw[2]; tz+=Rm[0][2]*tw[0]+Rm[1][2]*tw[1]+Rm[2][2]*tw[2];
  double acc[3],p0[3]={p[0],p[1],p[2]}; for (int i=0;i<3;i++) acc[i]=(Rm[0][i]*fw[0]+Rm[1][i]*fw[1]+Rm[2][i]*fw[2])/d->m;
  for (int i=0;i<3;i++) { v[i]+=dt*(fw[i]/d->m-(i==2?G:0)); p[i]+=dt*v[i]; }
  w[0]+=dt*((tx-(d->I[2]-d->I[1])*w[1]*w[2])/d->I[0]-.3*w[0]); w[1]+=dt*((ty-(d->I[0]-d->I[2])*w[0]*w[2])/d->I[1]-.3*w[1]); w[2]+=dt*(tz/d->I[2]-.3*w[2]);
  double q0=q[0],q1=q[1],q2=q[2],q3=q[3],h=dt/2; q[0]+=h*(-q1*w[0]-q2*w[1]-q3*w[2]); q[1]+=h*(q0*w[0]+q2*w[2]-q3*w[1]); q[2]+=h*(q0*w[1]-q1*w[2]+q3*w[0]); q[3]+=h*(q0*w[2]+q1*w[1]-q2*w[0]);
  double nn=sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]); for (int i=0;i<4;i++) q[i]/=nn;
  // what the chip's sensors report (same errors as sim.c)
  fc_in_t *in=&W.in; double sm=0; for (int i=0;i<n;i++) sm+=sp[i]/n; W.bd+=dt*N()*.6*sqrt(1/dt)*.02;
  for (int i=0;i<3;i++) { W.wf[i]+=.4*(W.wdl[1][i]-W.wf[i]); W.wdl[1][i]=W.wdl[0][i]; W.wdl[0][i]=w[i]; in->gyro[i]=fmin(34.9,fmax(-34.9,W.wf[i]+W.gb[i]+.0015*N()+W.viba*sm*sin(6.2832*W.vibf*t+i))); in->acc[i]=fmin(156,fmax(-156,acc[i]+W.ab[i]+.03*N()+4*sm*sin(6.2832*W.vibf*t+2*i))); }
  { double a=d->mount[0],b=d->mount[1]; for (int j=0;j<2;j++) { float *s=j?in->gyro:in->acc; double ax=s[0],ay=s[1],az=s[2]; s[0]=ax-b*az; s[1]=ay+a*az; s[2]=az+b*ax-a*ay; } }
  in->baro_new=W.k%20==0; if (in->baro_new) in->baro_alt=p[2]+W.pr+W.bd+.06*N()-.15*sm;
  W.yaw=atan2(Rm[1][0],Rm[0][0]); double hh=(p[2]-surf(p[0],p[1],p[2]))/fmax(.3,Rm[2][2]),vf=v[0]*cos(W.yaw)+v[1]*sin(W.yaw),vl=-v[0]*sin(W.yaw)+v[1]*cos(W.yaw),hx=fmax(hh,.02);
  in->range_new=W.k%33==5; if (in->range_new) { in->range=fmax(.02,hh*W.rsc+.004*N()+.004*hh*N()); in->range_ok=hh<3.5&&U()>.01; }
  W.fl[0]+=.1*(W.fsc*(vf/hx-w[1])-W.fl[0]); W.fl[1]+=.1*(W.fsc*(vl/hx+w[0])-W.fl[1]); in->flow_new=W.k%10==3; if (in->flow_new) { in->flow[0]=W.fl[0]+.05*N(); in->flow[1]=W.fl[1]+.05*N(); in->flow_ok=hh>.08&&U()>.03&&!W.dark; }
  in->dt=dt; in->sensors_ok=1; in->vbat=W.vb+.02*N(); in->usb_power=0; for (int i=0;i<4;i++) in->motor_present[i]=i<n&&W.plug[i]; in->tail_cable=d->tri&&W.tail;
  in->roll=W.cur[0]; in->pitch=W.cur[1]; in->yaw=W.cur[2]; in->climb=W.cur[3]; in->buttons=W.cb; in->link_age=t-W.last;
  fc_step(&W.f,in,&W.out);
  // the game: rings in order, then land on the pad
  int air_=W.f.phase>=FC_TAKEOFF&&W.f.phase<=FC_LANDING; W.tilt=acos(fmin(1,fmax(-1,Rm[2][2])))/D2R;
  if (W.f.airborne) { if (W.done||W.t0<0) { W.t0=t; W.gate=W.done=W.bumps=0; } W.flown=1; }
  if (W.t0>=0&&!W.done) W.race=t-W.t0;
  if (W.t0>=0&&!W.done&&W.gate<NG) { const double *g=GT[W.gate]; double c=cos(g[3]*D2R),s=sin(g[3]*D2R),a=(p0[0]-g[0])*c+(p0[1]-g[1])*s,b=(p[0]-g[0])*c+(p[1]-g[1])*s,l=-(p[0]-g[0])*s+(p[1]-g[1])*c; if (a*b<=0&&a!=b&&hypot(l,p[2]-g[2])<GR) W.gate++; }
  if (W.gate==NG&&!W.done&&W.flown&&!air_&&hypot(p[0]-PAD[0],p[1]-PAD[1])<.5&&W.tilt<15) W.done=1;
  W.tbad=W.flown&&!air_&&W.tilt>15?W.tbad+dt:0; int lost=fabs(p[0])>5.3||fabs(p[1])>4.3||p[2]>3.1||p[2]<-.3; if (W.tbad>3||lost) { W.crashes++; place(); }
  W.k++; W.t+=dt; }

static char OUT[8192];
static const char *state(void) {   // one JSON line for the screen
  snprintf(OUT,sizeof OUT,"{\"p\":[%.4f,%.4f,%.4f],\"q\":[%.5f,%.5f,%.5f,%.5f],\"m\":[%.2f,%.2f,%.2f,%.2f],\"sv\":%.2f,\"ph\":%d,\"r\":%d,\"txt\":\"%s\",\"v\":%.2f,\"h\":%.2f,\"f\":%d,\"spd\":%.2f,\"g\":%d,\"done\":%d,\"time\":%.2f,\"bumps\":%d,\"cr\":%d,\"hit\":%d,\"plug\":[%d,%d,%d,%d],\"tail\":%d,\"dark\":%d,\"breeze\":%d,\"tri\":%d,\"mass\":%.0f,\"uneven\":%.0f,\"off\":%.1f,\"lift\":%.1f,\"arm\":%.4f,\"soc\":%.3f}\n",
    W.p[0],W.p[1],W.p[2],W.q[0],W.q[1],W.q[2],W.q[3],W.sp[0],W.sp[1],W.sp[2],W.sp[3],W.servo,W.f.phase,W.f.reason,fc_status_text(&W.f),W.vb,W.f.z,W.f.t_noflow<.3f,hypot(W.v[0],W.v[1]),W.gate,W.done,W.race,W.bumps,W.crashes,W.hit,W.plug[0],W.plug[1],W.plug[2],W.plug[3],W.tail,W.dark,W.breeze,W.d.tri,W.d.m*1e3,
    100*(fmax(fmax(W.d.mis[0],W.d.mis[1]),fmax(W.d.mis[2],W.d.tri?0:W.d.mis[3]))-fmin(fmin(W.d.mis[0],W.d.mis[1]),fmin(W.d.mis[2],W.d.tri?9:W.d.mis[3]))),1e3*hypot(W.d.cg[0],W.d.cg[1]),W.d.tw,W.d.arm,W.soc); return OUT; }
static const char *world(void) {   // the room, sent once
  char *o=OUT,*e=OUT+sizeof OUT; o+=snprintf(o,e-o,"{\"world\":{\"room\":[[-5,5],[-4,4],[0,2.8]],\"pad\":[%.2f,%.2f],\"gr\":%.2f,\"gates\":[",PAD[0],PAD[1],GR);
  for (int i=0;i<NG;i++) o+=snprintf(o,e-o,"%s[%.3f,%.3f,%.3f,%.0f]",i?",":"",GT[i][0],GT[i][1],GT[i][2],GT[i][3]);
  o+=snprintf(o,e-o,"],\"boxes\":["); for (int i=0;i<NB;i++) o+=snprintf(o,e-o,"%s[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,\"%s\"]",i?",":"",BX[i].a[0],BX[i].a[1],BX[i].a[2],BX[i].b[0],BX[i].b[1],BX[i].b[2],BX[i].k); snprintf(o,e-o,"]}}\n"); return OUT; }
static void command(const char *s) {   // P roll pitch yaw climb buttons | N tri seed | M motor 0/1 | T 0/1 | H (home) | D dark | B breeze
  double a=0,b=0,c=0,e=0; int k=0,n=sscanf(s+1,"%lf %lf %lf %lf %d",&a,&b,&c,&e,&k), idle=W.f.phase<FC_TAKEOFF||W.f.phase==FC_STOPPED;
  if (*s=='P'&&n==5) { W.cur[0]=a; W.cur[1]=b; W.cur[2]=c; W.cur[3]=e; W.cb=k; W.last=W.t; }
  else if (*s=='N'&&n>=2) { memset(W.plug,0,sizeof W.plug); W.tail=0; build(a!=0,(uint64_t)b); }
  else if (*s=='M'&&n>=2&&idle&&a>=0&&a<4) W.plug[(int)a]=b!=0; else if (*s=='T'&&n>=1&&idle) W.tail=a!=0;
  else if (*s=='H') place(); else if (*s=='D'&&n>=1) W.dark=a!=0; else if (*s=='B'&&n>=1) W.breeze=a!=0; }

static int cmp(const void *a, const void *b) { double x=*(double*)a,y=*(double*)b; return (x>y)-(x<y); }
static int test(int tri, int n, int off, int verbose) {   // the scripted pilot sees what a person would see on screen, with a reaction delay
  int ok=0,crash=0,slow=0,bumps=0; double *tm=calloc(n,8);
  for (int i=0;i<n;i++) { W.t=0; W.k=0; W.crashes=0; W.tb=-9; W.last=0; W.cb=0; memset(W.cur,0,sizeof W.cur); for (int j=0;j<4;j++) W.plug[j]=j<(tri?3:4); W.tail=tri; build(tri,off+i); struct {double s[4]; int b;} Q[8]; memset(Q,0,sizeof Q); int qi=0,end=0;
    while (W.t<150&&!end) { if (W.k%20==0) { double s[4]={0}; int b=0; const double *p=W.p;
        if (W.f.phase==FC_READY&&!W.flown) b=W.k%400<200?1:0;
        if (W.f.phase==FC_FLYING) { int home=W.gate>=NG; double c=0,sn=0,g[3]; if (home) { g[0]=PAD[0]; g[1]=PAD[1]; g[2]=1; } else { const double *T=GT[W.gate]; c=cos(T[3]*D2R); sn=sin(T[3]*D2R); double al=(p[0]-T[0])*c+(p[1]-T[1])*sn, lt=-(p[0]-T[0])*sn+(p[1]-T[1])*c, ah=al<-.6&&(fabs(lt)>.12||fabs(p[2]-T[2])>.12)||al>.3?-.6:.5; g[0]=T[0]+c*ah; g[1]=T[1]+sn*ah; g[2]=T[2]; }
          double dx=g[0]-p[0],dy=g[1]-p[1],dd=hypot(dx,dy),e=home?0:remainder(atan2(sn,c)-W.yaw,2*M_PI); double fx=dx*cos(W.yaw)+dy*sin(W.yaw),fy=-dx*sin(W.yaw)+dy*cos(W.yaw),k=fmin(.75,dd*.9)/fmax(dd,.01);
          s[1]=fx*k; s[0]=-fy*k; s[2]=fmax(-1,fmin(1,-e*1.2)); s[3]=fmax(-1,fmin(1,(g[2]-p[2])*1.6)); if (home&&dd<.12&&hypot(W.v[0],W.v[1])<.15) b=2; }
        memcpy(Q[qi%8].s,s,sizeof s); Q[qi%8].b=b; int r=(qi+2)%8; qi++; if (U()>.05) { memcpy(W.cur,Q[r].s,sizeof W.cur); W.cb=Q[r].b; W.last=W.t; } }
      step(); if (W.crashes||W.done) end=1; }
    if (W.done) { tm[ok++]=W.race; bumps+=W.bumps; } else if (W.crashes) crash++; else slow++;
    if (verbose&&!W.done) printf("  drone %d: %s at ring %d, t %.1f, pos %.2f %.2f %.2f, phase %d, %s, bumps %d, %.0f g, lift %.2f\n",off+i,W.crashes?"crash":"not finished",W.gate,W.t,W.p[0],W.p[1],W.p[2],W.f.phase,fc_reason_text(W.f.reason),W.bumps,W.d.m*1e3,W.d.tw); }
  qsort(tm,ok,8,cmp); printf("%d motors: %d/%d finished the course, %d crashed, %d did not finish | time median %.0f s, slowest %.0f s | bumps %d\n",tri?3:4,ok,n,crash,slow,ok?tm[ok/2]:0,ok?tm[ok-1]:0,bumps); free(tm); return ok<n; }

static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t); return t.tv_sec+t.tv_nsec*1e-9; }
int main(int c, char **a) {
  if (c>3&&!strcmp(a[1],"test")) return test(atoi(a[2]),atoi(a[3]),c>4?atoi(a[4]):0,c>5?(W.breeze=atoi(a[5])&1,W.dark=atoi(a[5])>>1&1,1):1);
  fputs(world(),stdout); fflush(stdout);
  W.tb=-9; W.last=-99; build(0,(uint64_t)time(0)); fcntl(0,F_SETFL,O_NONBLOCK); char buf[4096]; size_t len=0; double r0=now()-W.t; long fr=0;
  for (;;) { ssize_t g; while ((g=read(0,buf+len,sizeof buf-1-len))>0) { len+=g; buf[len]=0; char *s=buf,*e; while ((e=strchr(s,'\n'))) { *e=0; command(s); s=e+1; } len=strlen(s); memmove(buf,s,len+1); if (len>1000) len=0; }
    if (g==0) return 0;   // the server has gone
    double t=now()-r0; if (t-W.t>.25) { r0+=t-W.t-.02; t=now()-r0; } while (W.t<t) step();
    long f=(long)(W.t*60); if (f!=fr) { fr=f; fputs(state(),stdout); fflush(stdout); } usleep(1500); } }
