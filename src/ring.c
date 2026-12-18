/* Correlated-failure microsimulation prototype.
 * Single-lane ring road, IDM car following, humans + AVs.
 * AV faults arrive either independently or through common-mode triggers,
 * with the per-AV marginal fault rate held (approximately) constant.
 *
 * Build:  gcc -O3 -march=native -o ring ring.c -lm
 * Run:    ./ring <mode> <penetration> <rho> <seed> [hours] [N vehicles] [K models] [AV fault rate /veh-h] [brake share]
 *   K = number of distinct AV models; each trigger affects one model only,
 *       and trigger frequency scales with K so the per-AV fault rate is unchanged.
 *   mode 1 = "hotspot": a trigger sits at one location for TP seconds and
 *            each AV driving past it fails with probability Q.
 *   mode 2 = "flash":   at one instant, all AVs inside a zone of length Z
 *            fail together with probability Q.
 *   rho    = share of the AV fault rate that arrives through triggers
 *            (0 = fully independent, 1 = fully common-mode).
 * Output (one CSV row):
 *   mode,p,rho,seed,veh_hours,crashes,crashes_av_follower,tet_s,mean_speed,
 *   av_faults,human_faults,max_pileup_30s,veq,N,K,av_brake_faults
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>

#define NMAX 120        /* max vehicles */
static int N=60;        /* vehicles (arg 6) */
static int K=1;         /* number of distinct AV models/vendors (arg 7) */
#define RING 2000.0     /* ring length, m */
#define VLEN 5.0        /* vehicle length, m */
#define DT 0.1
#define WARM 300.0      /* fault-free warm-up, s */
#define DELAY 6         /* human reaction delay in steps (0.6 s) */
#define MAXTRIG 64
#define MAXCRASH 200000

/* fault rates, per vehicle-hour (inflated versus reality for statistics) */
#ifndef LAMBDA_H
#define LAMBDA_H 20.0
#endif
//  /* human distraction */
#ifndef LAMBDA_A
#define LAMBDA_A 4.0
#endif
//   /* AV fault: 5x rarer than human lapses */
#ifndef Q
#define Q 0.8   /* P(fail | exposed to trigger) */
#endif
#define TP 120.0        /* hotspot lifetime, s */
#define ZONE 300.0      /* flash zone length, m */
#define BMAX 8.0        /* physical braking limit, m/s^2 */

static double lam_a=LAMBDA_A;   /* AV fault rate per veh-h (arg 8 overrides) */
static double brake_share=0.5; /* brake share of independent faults (arg 9) */
static long avf_brake=0;
static uint64_t s[2];
static uint64_t rnd64(void){uint64_t a=s[0],b=s[1];s[0]=b;a^=a<<23;s[1]=a^b^(a>>17)^(b>>26);return s[1]+b;}
static double U(void){return (rnd64()>>11)*(1.0/9007199254740992.0);}
static double G(void){double u=U()+1e-300,v=U();return sqrt(-2*log(u))*cos(6.283185307179586*v);}

enum {F_NONE=0,F_BRAKE=1,F_BLIND=2,F_DISTRACT=3};

static double x[NMAX],v[NMAX],fault_until[NMAX],refr[NMAX];
static int isav[NMAX],ftype[NMAX],vendor[NMAX];
static double hx[DELAY+1][NMAX],hv[DELAY+1][NMAX];
static double crash_t[MAXCRASH];

static void start_av_fault(int i,int type,double t){
    ftype[i]=type;if(type==F_BRAKE)avf_brake++;
    fault_until[i]=t+(type==F_BRAKE?1.0+U():1.0+2.0*U());
}

int main(int argc,char**argv){
    if(argc<5){fprintf(stderr,"usage: mode p rho seed [hours]\n");return 1;}
    int mode=atoi(argv[1]);double p=atof(argv[2]),rho=atof(argv[3]);
    uint64_t seed=strtoull(argv[4],0,10);double hours=argc>5?atof(argv[5]):2.0;
    if(argc>6)N=atoi(argv[6]);if(argc>7)K=atoi(argv[7]);
    if(argc>8&&atof(argv[8])>=0)lam_a=atof(argv[8]);
    if(argc>9)brake_share=atof(argv[9]);
    if(N<2||N>NMAX||K<1){fprintf(stderr,"bad N or K\n");return 1;}
    s[0]=seed*0x9E3779B97F4A7C15ULL+12345;s[1]=seed^0xD1B54A32D192ED03ULL;
    for(int k=0;k<20;k++)rnd64();

    int nav=(int)floor(p*N+0.5);
    for(int i=0;i<N;i++)isav[i]=i<nav;
    for(int i=N-1;i>0;i--){int j=(int)(U()*(i+1));int t=isav[i];isav[i]=isav[j];isav[j]=t;}
    for(int i=0;i<N;i++){vendor[i]=(int)(U()*K);x[i]=i*RING/N;v[i]=15;ftype[i]=0;fault_until[i]=0;refr[i]=0;}
    for(int k=0;k<=DELAY;k++)for(int i=0;i<N;i++){hx[k][i]=x[i];hv[k][i]=v[i];}

    double trig_loc[MAXTRIG],trig_end[MAXTRIG];int trig_type[MAXTRIG],trig_vendor[MAXTRIG],ntrig=0;
    double T_end=WARM+hours*3600.0,t=0;
    long step=0,crashes=0,crashes_av=0,avf=0,hf=0;
    double tet=0,vsum=0;long vcount=0;
    double veq_sum=0;long veq_n=0;double veq=15,trig_rate=0; /* per second */
    int armed=0;
    double acc[NMAX],xprev[NMAX];

    while(t<T_end){
        int hidx=step%(DELAY+1);            /* oldest slot = state DELAY steps ago */
        int faults_on=t>=WARM;
        if(faults_on&&!armed){
            armed=1;veq=veq_n?veq_sum/veq_n:15;
            double la=lam_a/3600.0;
            if(mode==1)trig_rate=K*rho*la/(Q*TP*veq/RING);
            else trig_rate=K*rho*la/(Q*ZONE/RING);
        }
        if(!faults_on&&t>=WARM-100){for(int i=0;i<N;i++)veq_sum+=v[i];veq_n+=N;}

        /* ---- fault arrivals ---- */
        if(faults_on){
            for(int i=0;i<N;i++){
                if(ftype[i]&&t>=fault_until[i])ftype[i]=0;
                if(ftype[i])continue;
                if(isav[i]){
                    if(U()<(1-rho)*lam_a/3600.0*DT){start_av_fault(i,U()<brake_share?F_BRAKE:F_BLIND,t);avf++;}
                }else if(U()<LAMBDA_H/3600.0*DT){ftype[i]=F_DISTRACT;fault_until[i]=t+1.0+2.0*U();hf++;}
            }
            if(nav>0&&U()<trig_rate*DT){
                double loc=U()*RING;int type=U()<0.5?F_BRAKE:F_BLIND;int tv=(int)(U()*K);
                if(mode==1){
                    if(ntrig<MAXTRIG){trig_loc[ntrig]=loc;trig_end[ntrig]=t+TP;trig_type[ntrig]=type;trig_vendor[ntrig]=tv;ntrig++;}
                }else{
                    for(int i=0;i<N;i++)if(isav[i]&&!ftype[i]&&vendor[i]==tv){
                        double d=fmod(x[i]-loc+1e6*RING,RING);
                        if(d<ZONE&&U()<Q){start_av_fault(i,type,t);avf++;}
                    }
                }
            }
            for(int k=0;k<ntrig;)if(t>=trig_end[k]){ntrig--;trig_loc[k]=trig_loc[ntrig];trig_end[k]=trig_end[ntrig];trig_type[k]=trig_type[ntrig];trig_vendor[k]=trig_vendor[ntrig];}else k++;
        }

        /* ---- accelerations ---- */
        for(int i=0;i<N;i++){
            int l=(i+1)%N;double wrap=(i==N-1)?RING:0;
            double gap=x[l]-x[i]-VLEN+wrap,dv=v[i]-v[l];
            double v0=30,T,a,b=2.0,s0=2.0,A;
            if(isav[i]){T=1.0;a=1.5;}
            else{T=1.5;a=1.2;gap=hx[hidx][l]-hx[hidx][i]-VLEN+wrap;dv=hv[hidx][i]-hv[hidx][l];}
            if(gap<0.1)gap=0.1;
            double freeterm=1-pow(v[i]/v0,4);
            double ss=s0+fmax(0,v[i]*T+v[i]*dv/(2*sqrt(a*b)));
            A=a*(freeterm-(ss/gap)*(ss/gap));
            if(!isav[i])A+=0.3*G();
            if(ftype[i]==F_BRAKE)A=-4.0;
            else if(ftype[i]==F_BLIND)A=a*freeterm;
            else if(ftype[i]==F_DISTRACT)A=0.0;
            if(A<-BMAX)A=-BMAX;
            acc[i]=A;
        }
        /* ---- integrate ---- */
        for(int i=0;i<N;i++){
            xprev[i]=x[i];
            double vn=v[i]+acc[i]*DT;if(vn<0)vn=0;
            x[i]+=0.5*(v[i]+vn)*DT;v[i]=vn;
        }
        /* ---- hotspot exposure ---- */
        if(mode==1&&ntrig>0)for(int i=0;i<N;i++)if(isav[i]&&!ftype[i]){
            double p0=fmod(xprev[i],RING),p1=fmod(x[i],RING);
            for(int k=0;k<ntrig;k++){
                double loc=trig_loc[k];
                int crossed=(p1>=p0)?(p0<=loc&&loc<p1):(loc>=p0||loc<p1);
                if(crossed&&vendor[i]==trig_vendor[k]&&U()<Q){start_av_fault(i,trig_type[k],t);avf++;break;}
            }
        }
        /* ---- crashes and conflicts ---- */
        for(int i=0;i<N;i++){
            int l=(i+1)%N;double wrap=(i==N-1)?RING:0;
            double gap=x[l]-x[i]-VLEN+wrap,dv=v[i]-v[l];
            if(gap<=0){
                if(faults_on&&t>=refr[i]){
                    if(crashes<MAXCRASH)crash_t[crashes]=t;
                    crashes++;if(isav[i])crashes_av++;
                }
                x[i]=x[l]+wrap-VLEN-1.0;if(v[i]>v[l])v[i]=v[l];
                refr[i]=t+5.0;ftype[i]=0;
            }else if(faults_on&&dv>0&&gap/dv<1.5)tet+=DT;
        }
        if(faults_on){for(int i=0;i<N;i++)vsum+=v[i];vcount+=N;}
        for(int i=0;i<N;i++){hx[hidx][i]=x[i];hv[hidx][i]=v[i];}
        step++;t=step*DT;
    }
    /* largest number of crashes inside any 30 s window */
    long maxpile=0,j=0,nc=crashes<MAXCRASH?crashes:MAXCRASH;
    for(long i=0;i<nc;i++){while(crash_t[i]-crash_t[j]>30.0)j++;if(i-j+1>maxpile)maxpile=i-j+1;}
    printf("%d,%.2f,%.2f,%llu,%.1f,%ld,%ld,%.1f,%.3f,%ld,%ld,%ld,%.2f,%d,%d,%ld\n",mode,p,rho,
           (unsigned long long)seed,N*hours,crashes,crashes_av,tet,vsum/vcount,avf,hf,maxpile,veq,N,K,avf_brake);
    return 0;
}
