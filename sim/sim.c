// Flight simulator for the FlyChip firmware core. Physics here is independent of the controller:
// the controller only ever sees noisy sensors, never the true state or the drone's true properties.
#include "../flight/flight.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define G 9.80665
#define D2R 0.017453292
static uint64_t S; static double U(void){ S^=S<<13; S^=S>>7; S^=S<<17; return (S>>11)*(1.0/9007199254740992.0); }
static double R(double a,double b){return a+(b-a)*U();}
static double N(void){ double u=U()+1e-12; return sqrt(-2*log(u))*cos(6.28318530718*U()); }

typedef struct { int tri; double m,arm,I[3],Tmax,tau,curve,cq,mis[4],cg[2],batt_r,cap,wind,gust,drag,tw,mount[2]; } drone_t;
typedef enum { S_NORMAL, S_LINKLOSS, S_LOWBATT, S_STOP, S_KICK, S_DEADMOTOR, S_DARK } scen_t;
typedef struct { int took_off, landed, crashed, reason; double max_tilt, tilt_err, alt_err, wobble, land_v, t_end, airtime, drift; float b[3]; } res_t;

static drone_t rnd(int tri){ drone_t d; d.tri=tri; d.m=R(.028,.140); d.arm=.030+.045*(d.m-.028)/.112*R(.8,1.2);
  double k=R(.45,.70); d.I[0]=d.m*pow(k*d.arm,2); d.I[1]=d.I[0]*R(.9,1.3); d.I[2]=(d.I[0]+d.I[1])*R(.85,1.0);
  d.tw=R(1.7,3.0); d.Tmax=d.tw*d.m*G/(tri?3:4); d.tau=R(.030,.065); d.curve=R(.4,1.0); d.cq=R(.006,.012);
  for(int i=0;i<4;i++) d.mis[i]=R(.92,1.08); d.cg[0]=R(-.004,.004)*d.arm/.05; d.cg[1]=R(-.004,.004)*d.arm/.05;
  d.batt_r=R(.03,.07); d.cap=R(.9,1.1); d.wind=0; d.gust=0; d.drag=R(.15,.4); d.mount[0]=R(-1,1)*D2R; d.mount[1]=R(-1,1)*D2R; return d; }

static res_t fly(drone_t d, scen_t sc, uint64_t seed, FILE *log){
  S=seed*0x9E3779B97F4A7C15ull+77; for(int i=0;i<9;i++)U();
  fc_t f; fc_init(&f); fc_in_t in; memset(&in,0,sizeof in); fc_out_t out; memset(&out,0,sizeof out); res_t r; memset(&r,0,sizeof r);
  double q[4]={1,0,0,0},w[3]={0},p[3]={0,0,.02},v[3]={0},sp[4]={0},servo=0,wd[3]={0},soc=1,vb=4.15,gb[3],ab[3],bd=0;
  { double a=R(-3,3)*D2R,b=R(-3,3)*D2R; q[0]=1; q[1]=a/2; q[2]=b/2; double n=sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]); for(int i=0;i<3;i++)q[i]/=n; }
  for(int i=0;i<3;i++){gb[i]=R(-1,1)*D2R; ab[i]=R(-.2,.2);} double vibf=R(120,240), viba=R(2,8)*D2R; double pr=R(100000,102000)*0+R(-50,50);
  // remote link: packets at 50 Hz, delayed, some lost
  struct pk{double t,s[4];int b;} Q[64]; int qh=0,qt=0; double last=-9; double cur[4]={0}; int cb=0;
  double t0=-1,ta=0,sw=0,se=0; int nw=0,ne=0; double hx=0,hy=0; const double dt=.001; double acc[3]={0,0,G}; int was=0; double tot=R(.04,.09);
  double svt=R(.03,.06),fsc=R(.9,1.1),fl[2]={0},rsc=R(.98,1.02); double wf[3]={0},wdl[2][3]={{0}}; double hold=0; int hold_ok=0;
  for(long k=0;k<60000;k++){ double t=k*dt;
    double st[4]={0}; int b=0; double T=t0<0?-1:t-t0;
    // the "pilot"
    if(f.phase==FC_READY && t>2.2 && t<8 && !was) b=FC_BTN_TAKEOFF;
    if(T>=0 && (sc==S_NORMAL||sc==S_DARK)){ if(T>7&&T<8.2)st[1]=.8; if(T>8.4&&T<9.6)st[1]=-.8; if(T>11&&T<12.2)st[0]=.8; if(T>12.4&&T<13.6)st[0]=-.8;
      if(T>15&&T<17)st[2]=1; if(T>18&&T<19.5)st[3]=1; if(T>21&&T<22)st[3]=-.8; if(T>24)b|=FC_BTN_LAND; }
    if(sc==S_KICK && T>0 && fabs(T-6)<.0005){ w[0]+=R(4,7)*(U()<.5?-1:1); w[1]+=R(4,7)*(U()<.5?-1:1);} 
    if(sc==S_KICK && T>10) b|=FC_BTN_LAND;
    if(sc==S_STOP && T>6) b|=FC_BTN_STOP;
    int linkup=!(sc==S_LINKLOSS && T>6); if(sc==S_LOWBATT && T>5){ soc=fmin(soc,.15); soc-=dt*.01; }
    if(sc==S_DEADMOTOR && T>6) d.mis[1]=0;
    if(k%20==0 && linkup && U()>.05){ Q[qt%64].t=t+tot+R(0,.03); memcpy(Q[qt%64].s,st,sizeof st); Q[qt%64].b=b; qt++; }
    while(qh<qt && Q[qh%64].t<=t){ memcpy(cur,Q[qh%64].s,sizeof cur); cb=Q[qh%64].b; last=t; qh++; }
    // motors (first-order speed lag) and battery sag
    double I=0, F[4]={0}; int n=d.tri?3:4;
    for(int i=0;i<n;i++){ double tgt=out.motor[i]*vb/3.9; sp[i]+=dt/(d.tau*(tgt<sp[i]?1.3:1))*(tgt-sp[i]); F[i]=d.Tmax*d.mis[i]*(d.curve*sp[i]*sp[i]+(1-d.curve)*sp[i]); if(sp[i]<0)F[i]=0; I+=out.motor[i]*sp[i]*(d.Tmax*1000/G)/4.5/3.7*1.1; }
    soc-=I*dt/3600/(d.m*1000*.0045*d.cap); if(soc<0)soc=0; double ocv=soc>.1?3.55+.6*soc:3.0+6.1*soc; vb+=.02*(ocv-I*d.batt_r-.05-vb);
    servo+=dt/svt*(out.servo-servo);
    // forces and torques
    double tx=0,ty=0,tz=0,Fz=0,Fy=0;
    static const double qx[4]={.7071,.7071,-.7071,-.7071},qy[4]={.7071,-.7071,.7071,-.7071},qd[4]={1,-1,-1,1}, trx[3]={.5,.5,-1},trY[3]={.866,-.866,0},trd[3]={1,-1,1};
    for(int i=0;i<n;i++){ double x=(d.tri?trx[i]:qx[i])*d.arm-d.cg[0],y=(d.tri?trY[i]:qy[i])*d.arm-d.cg[1],fz=F[i],fy=0,dir=d.tri?trd[i]:qd[i];
      if(d.tri&&i==2){ double a=servo*30*D2R; fz=F[i]*cos(a); fy=F[i]*-sin(a); } // tail tilt
      tx+=y*fz; ty+=-x*fz; tz+=dir*d.cq*F[i]+x*fy; Fz+=fz; Fy+=fy; }
    for(int i=0;i<3;i++) wd[i]+=dt/.6*(-wd[i])+d.gust*sqrt(2*dt/.6)*N()*(i==2?.4:1);
    double Rm[3][3]={{1-2*(q[2]*q[2]+q[3]*q[3]),2*(q[1]*q[2]-q[0]*q[3]),2*(q[1]*q[3]+q[0]*q[2])},{2*(q[1]*q[2]+q[0]*q[3]),1-2*(q[1]*q[1]+q[3]*q[3]),2*(q[2]*q[3]-q[0]*q[1])},{2*(q[1]*q[3]-q[0]*q[2]),2*(q[2]*q[3]+q[0]*q[1]),1-2*(q[1]*q[1]+q[2]*q[2])}};
    double air[3]={v[0]-d.wind*(p[2]>.3)-wd[0],v[1]-wd[1],v[2]-wd[2]*(p[2]>.3)}, fw[3];
    for(int i=0;i<3;i++) fw[i]=Rm[i][2]*Fz+Rm[i][1]*Fy - d.m*d.drag*air[i];
    // gusts also twist the airframe a little
    tx+=d.I[0]*6*wd[1]; ty-=d.I[1]*6*wd[0];
    // ground: four soft feet
    int touch=0; for(int c=0;c<4;c++){ double bx=qx[c]*d.arm,by=qy[c]*d.arm,bz=-.02; double h=p[2]+Rm[2][0]*bx+Rm[2][1]*by+Rm[2][2]*bz;
      if(h<0){ touch=1; double wv=w[0]*by-w[1]*bx, hv=v[2]+wv, kf=d.m*G/4/.002, cf=2*.6*sqrt(kf*d.m/4); double N0=fmax(0,-kf*h-cf*hv); fw[2]+=N0; tx+=by*N0; ty-=bx*N0; for(int i=0;i<2;i++) fw[i]-=N0*.6*tanh(v[i]/.05); tz-=N0*d.arm*.5*tanh(w[2]/.2);} }
    double sf[3]; for(int i=0;i<3;i++) sf[i]=(Rm[0][i]*fw[0]+Rm[1][i]*fw[1]+Rm[2][i]*fw[2])/d.m;
    for(int i=0;i<3;i++) acc[i]=sf[i];
    double pv=v[2]; for(int i=0;i<3;i++){ v[i]+=dt*(fw[i]/d.m-(i==2?G:0)); p[i]+=dt*v[i]; }
    w[0]+=dt*((tx-(d.I[2]-d.I[1])*w[1]*w[2])/d.I[0]-.3*w[0]); w[1]+=dt*((ty-(d.I[0]-d.I[2])*w[0]*w[2])/d.I[1]-.3*w[1]); w[2]+=dt*(tz/d.I[2]-.3*w[2]);
    double q0=q[0],q1=q[1],q2=q[2],q3=q[3],h=dt/2; q[0]+=h*(-q1*w[0]-q2*w[1]-q3*w[2]); q[1]+=h*(q0*w[0]+q2*w[2]-q3*w[1]); q[2]+=h*(q0*w[1]-q1*w[2]+q3*w[0]); q[3]+=h*(q0*w[2]+q1*w[1]-q2*w[0]);
    double nn=sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]); for(int i=0;i<4;i++)q[i]/=nn;
    // sensors
    double sm=0; for(int i=0;i<n;i++)sm+=sp[i]/n; bd+=dt*N()*.6*sqrt(1/dt)*.02;
    for(int i=0;i<3;i++){ wf[i]+=.4*(wdl[1][i]-wf[i]); wdl[1][i]=wdl[0][i]; wdl[0][i]=w[i];   // sensor filter + transport delay, about 3.5 ms in all
      in.gyro[i]=wf[i]+gb[i]+.0015*N()+viba*sm*sin(6.2832*vibf*t+i); in.acc[i]=acc[i]+ab[i]+.03*N()+4*sm*sin(6.2832*vibf*t+2*i); if(in.gyro[i]>34.9)in.gyro[i]=34.9; if(in.gyro[i]<-34.9)in.gyro[i]=-34.9; }
    { double a=d.mount[0],b2=d.mount[1]; double ax=in.acc[0],ay=in.acc[1],az=in.acc[2]; in.acc[0]=ax-b2*az; in.acc[1]=ay+a*az; in.acc[2]=az+b2*ax-a*ay; ax=in.gyro[0];ay=in.gyro[1];az=in.gyro[2]; in.gyro[0]=ax-b2*az; in.gyro[1]=ay+a*az; in.gyro[2]=az+b2*ax-a*ay; }
    in.baro_new=(k%20)==0; if(in.baro_new) in.baro_alt=p[2]+pr+bd+.06*N()-.15*sm;   // prop wash shifts pressure
    { double hh=p[2]/fmax(.3,Rm[2][2]), yw=atan2(Rm[1][0],Rm[0][0]), vf=v[0]*cos(yw)+v[1]*sin(yw), vl=-v[0]*sin(yw)+v[1]*cos(yw);
      in.range_new=(k%33)==5; if(in.range_new){ in.range=hh*rsc+.004*N()+.004*hh*N(); if(in.range<.02)in.range=.02; in.range_ok=hh<3.5&&U()>.01; }
      double hx1=fmax(hh,.02); fl[0]+=.1*(fsc*(vf/hx1-w[1])-fl[0]); fl[1]+=.1*(fsc*(vl/hx1+w[0])-fl[1]);   // sensor averages over 10 ms, scale is off by up to 10 %
      in.flow_new=(k%10)==3; if(in.flow_new){ in.flow[0]=fl[0]+.05*N(); in.flow[1]=fl[1]+.05*N(); in.flow_ok=hh>.08&&U()>.03&&sc!=S_DARK; } if(sc==S_DARK) in.range_ok=0; }
    in.dt=dt; in.sensors_ok=1; in.vbat=vb+.02*N(); in.usb_power=0; for(int i=0;i<4;i++) in.motor_present[i]=i<n; in.tail_cable=d.tri;
    in.roll=cur[0]; in.pitch=cur[1]; in.yaw=cur[2]; in.climb=cur[3]; in.buttons=cb; in.link_age=t-last;
    fc_step(&f,&in,&out);
    // score
    double cz=1-2*(q[1]*q[1]+q[2]*q[2]), tilt=acos(fmin(1,fmax(-1,cz)))/D2R;
    if(f.phase==FC_TAKEOFF && t0<0){t0=t;was=1;}
    if(p[2]>.3) r.took_off=1;
    if(f.airborne){ ta+=dt; if(tilt>r.max_tilt)r.max_tilt=tilt; double ar=atan2(Rm[2][1],Rm[2][2]),ap=asin(fmax(-1,fmin(1,-Rm[2][0]))); if(T>4&&T<7&&f.phase==FC_FLYING){ double e=hypot(ar-f.sp_roll,ap-f.sp_pitch)/D2R; se+=e*e; ne++; }
      if(T>4&&T<7&&f.phase==FC_FLYING){ sw+=w[0]*w[0]+w[1]*w[1]; nw++; if(!hold_ok){hold=p[2];hold_ok=1;hx=p[0];hy=p[1];} double e=fabs(p[2]-hold); if(e>r.alt_err)r.alt_err=e; r.drift=hypot(p[0]-hx,p[1]-hy);} }
    if(touch && r.took_off && !r.landed){ r.landed=1; r.land_v=-pv; if(tilt>30) r.crashed=1; }
    if(r.took_off && tilt>70) r.crashed=1;
    if(log && k%20==0) fprintf(log,"%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.1f,%.1f,%.2f\n",t,p[0],p[1],p[2],atan2(Rm[2][1],Rm[2][2])/D2R,-asin(Rm[2][0])/D2R,f.sp_roll/D2R,f.sp_pitch/D2R,f.z_sp,f.z,f.phase,f.b[0],f.b[1],vb);
    if(was && (f.phase==FC_STOPPED||f.phase==FC_NOT_READY||f.phase==FC_READY)){ if(!r.reason) r.reason=f.reason; if(f.phase==FC_STOPPED && hold!=-99){ hold=-99; } if((p[2]<.03&&(r.landed||!r.took_off))||t>58){ r.t_end=t; if(tilt>30&&r.took_off) r.crashed=1; break; } }
  }
  r.tilt_err=ne?sqrt(se/ne):0; r.wobble=nw?sqrt(sw/nw)/D2R:0; r.airtime=ta; memcpy(r.b,f.b,sizeof f.b); return r; }

static int cmpd(const void*a,const void*b){double x=*(double*)a,y=*(double*)b;return(x>y)-(x<y);}
static void batch(const char*name,int tri,scen_t sc,double wind,double gust,int n,int want_reason,int verbose){
  int off=getenv("SEED")?atoi(getenv("SEED")):0; int ok=0,cr=0,no=0,hard=0,wr=0; double *te=malloc(8*n),*ae=malloc(8*n),*wo=malloc(8*n),*lv=malloc(8*n),*dr=malloc(8*n);
  for(int i=0;i<n;i++){ S=1000003ull*(i+1+off)+tri*77+sc*991+(uint64_t)(gust*100); for(int j=0;j<9;j++)U(); drone_t d=rnd(tri); d.wind=wind; d.gust=gust; res_t r=fly(d,sc,i+1+off,0);
    te[i]=r.tilt_err; ae[i]=r.alt_err*100; wo[i]=r.wobble; lv[i]=r.land_v; dr[i]=r.drift; int bad=0;
    if(r.crashed&&!(sc==S_STOP&&r.reason==FC_E_STOP_PRESSED)){cr++;bad=1;} else if(!r.took_off||!r.landed){no++;bad=1;} else if(r.land_v>1.2&&sc!=S_STOP){hard++;bad=1;} else if(r.t_end<=0){wr++;bad=1;} else if(want_reason>=0&&r.reason!=want_reason){wr++;bad=1;} ok+=!bad;
    if(bad&&verbose) printf("   #%d drift%.1f crash%d off%d land%d reason%d v%.2f tilt%.0f m%.0fg arm%.0f tw%.1f tau%.0fms Ixx%.1e b_true%.0f b=%.0f/%.0f/%.0f wob%.0f tend%.1f\n",i,r.drift,r.crashed,r.took_off,r.landed,r.reason,r.land_v,r.max_tilt,d.m*1e3,d.arm*1e3,d.tw,d.tau*1e3,d.I[0],4*d.arm*.707*d.Tmax/d.I[0],r.b[0],r.b[1],r.b[2],r.wobble,r.t_end); }
  qsort(te,n,8,cmpd);qsort(ae,n,8,cmpd);qsort(wo,n,8,cmpd);qsort(lv,n,8,cmpd);qsort(dr,n,8,cmpd); int h=n/2,q=(int)(n*.95);
  printf("%-34s %4d/%d ok | crash %d, no-flight %d, hard landing %d, did not stop right %d | level err %.1f/%.1f deg | sideways drift in 3 s %.1f/%.1f m | height hold %.0f/%.0f cm | wobble %.1f/%.1f deg/s | touchdown %.2f/%.2f m/s\n",name,ok,n,cr,no,hard,wr,te[h],te[q],dr[h],dr[q],ae[h],ae[q],wo[h],wo[q],lv[h],lv[q]);
  free(te);free(ae);free(wo);free(lv); }
int main(int c,char**a){ // sim <scenario 0-8> <flights> [v]   |   sim log <tri 0/1> <drone nr>
  if(c>3&&!strcmp(a[1],"log")){ int tri=atoi(a[2]),i=atoi(a[3]); S=1000003ull*(i+1)+tri*77; for(int j=0;j<9;j++)U(); drone_t d=rnd(tri); d.gust=.15; char fn[64]; sprintf(fn,"build/flight_%d_%d.csv",tri,i); FILE*f=fopen(fn,"w"); fprintf(f,"t,x,y,z,roll,pitch,sp_roll,sp_pitch,z_sp,z_est,phase,b0,b1,vbat\n"); fly(d,S_NORMAL,i+1,f); fclose(f); return 0; }
  static const struct{const char*n;int tri;scen_t s;double w,g;int r;} T[9]={ {"4 motors, indoors",0,S_NORMAL,0,.15,-1},{"4 motors, breeze 3 m/s + gusts",0,S_NORMAL,3,1.0,-1},{"3 motors, indoors",1,S_NORMAL,0,.15,-1},{"3 motors, breeze 3 m/s + gusts",1,S_NORMAL,3,1.0,-1},
   {"knocked hard in flight",0,S_KICK,0,.3,-1},{"phone disconnects",0,S_LINKLOSS,0,.3,FC_E_NO_REMOTE},{"battery runs flat",0,S_LOWBATT,0,.3,FC_E_BATTERY},{"dark room, no floor view",0,S_DARK,0,.15,-1},{"STOP pressed at 1 m",0,S_STOP,0,.3,FC_E_STOP_PRESSED} };
  int k=c>1?atoi(a[1])%9:0,n=c>2?atoi(a[2]):100; batch(T[k].n,T[k].tri,T[k].s,T[k].w,T[k].g,n,T[k].r,c>3); return 0; }
