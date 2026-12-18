/* Correlated-failure microsimulation, open road with an on-ramp.
 * Single mainline lane, 3 km, open boundaries. Ramp vehicles join inside a
 * 200 m merge zone by gap acceptance. Same driver and fault models as
 * ring.c; hotspot mechanism only.
 *
 * Build: gcc -O3 -march=native -o merge merge.c -lm
 * Run:   ./merge <penetration> <rho> <seed> <main veh/h> <ramp veh/h>
 *                         [hours] [K models] [AV fault rate /veh-h] [brake share] [dist_mode]
 * Output (one CSV row):
 *   p,rho,seed,q_main,q_ramp,K,veh_hours,crashes,crashes_av_follower,tet_s,
 *   mean_speed,av_faults,av_brake_faults,human_faults,max_pileup_30s,
 *   throughput_vph,mean_travel_time_s,end_queue_main,end_queue_ramp,veq,av_veh_hours,dist_mode,av_km
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#define ROAD 3000.0
#define MZ0 1500.0
#define MZ1 1700.0
#define VLEN 5.0
#define DT 0.1
#define WARM 400.0
#define DELAY 6
#define MAXV 1500
#define MAXTRIG 64
#define MAXCRASH 200000
#ifndef LAMBDA_H
#define LAMBDA_H 20.0
#endif
#ifndef Q
#define Q 0.8   /* P(fail | exposed to trigger) */
#endif
#define TP 120.0
#define BMAX 8.0

typedef struct{double x,v,fu,refr,tin,hg[DELAY+1],hd[DELAY+1];int av,vendor,ft;}Veh;
static Veh a[MAXV];static int n=0;          /* a[0] is the most downstream vehicle */
static double crash_t[MAXCRASH];
static uint64_t s[2];
static uint64_t rnd64(void){uint64_t p=s[0],b=s[1];s[0]=b;p^=p<<23;s[1]=p^b^(p>>17)^(b>>26);return s[1]+b;}
static double U(void){return (rnd64()>>11)*(1.0/9007199254740992.0);}
static double G(void){double u=U()+1e-300,w=U();return sqrt(-2*log(u))*cos(6.283185307179586*w);}
enum{F_NONE=0,F_BRAKE=1,F_BLIND=2,F_DISTRACT=3};
static long avf=0,avf_brake=0,hf=0;
static int K=1;

static void av_fault(Veh*c,int type,double t){
    c->ft=type;c->fu=t+(type==F_BRAKE?1.0+U():1.0+2.0*U());avf++;if(type==F_BRAKE)avf_brake++;
}
static void insert_at(int idx,double x,double v,int av,double t,double gap,double dv){
    if(n>=MAXV){fprintf(stderr,"too many vehicles\n");exit(2);}
    memmove(&a[idx+1],&a[idx],(size_t)(n-idx)*sizeof(Veh));n++;
    Veh*c=&a[idx];c->x=x;c->v=v;c->av=av;c->vendor=(int)(U()*K);c->ft=0;c->fu=0;c->refr=0;c->tin=t;
    for(int k=0;k<=DELAY;k++){c->hg[k]=gap;c->hd[k]=dv;}
}

int main(int argc,char**argv){
    if(argc<6){fprintf(stderr,"usage: p rho seed q_main q_ramp [hours] [K] [lam_a] [brake_share]\n");return 1;}
    double p=atof(argv[1]),rho=atof(argv[2]);uint64_t seed=strtoull(argv[3],0,10);
    double qmain=atof(argv[4]),qramp=atof(argv[5]);
    double hours=argc>6?atof(argv[6]):2.0;if(argc>7)K=atoi(argv[7]);
    double lam_a=4.0,brake_share=0.5;
    if(argc>8&&atof(argv[8])>=0)lam_a=atof(argv[8]);
    if(argc>9)brake_share=atof(argv[9]);
    int dist_mode=argc>10?atoi(argv[10]):0;double avkm=0;
    s[0]=seed*0x9E3779B97F4A7C15ULL+12345;s[1]=seed^0xD1B54A32D192ED03ULL;for(int k=0;k<20;k++)rnd64();

    double trig_loc[MAXTRIG],trig_end[MAXTRIG];int trig_type[MAXTRIG],trig_vendor[MAXTRIG],ntrig=0;
    double T_end=WARM+hours*3600.0,t=0;long step=0,crashes=0,crashes_av=0,exits=0;
    double tet=0,vsum=0,vehsec=0,avsec=0,ttsum=0,veq_sum=0;long veq_n=0;
    double veq=25,trig_rate=0;int armed=0;
    long qm=0,qr=0;int next_main_av=U()<p,next_ramp_av=U()<p;double last_merge=-1e9;
    static double acc[MAXV],xprev[MAXV];

    while(t<T_end){
        int hidx=step%(DELAY+1),on=t>=WARM;
        if(on&&!armed){armed=1;veq=veq_n?veq_sum/veq_n:25;
            trig_rate=K*rho*(lam_a/3600.0)*(ROAD/veq)/(TP*Q);}
        if(!on&&t>=WARM-100){for(int i=0;i<n;i++)veq_sum+=a[i].v;veq_n+=n;}

        /* ---- demand ---- */
        if(U()<qmain/3600.0*DT)qm++;
        if(U()<qramp/3600.0*DT)qr++;
        if(qm>0){
            double T=next_main_av?1.0:1.5,ve=28,gap=1e6,dv=0;
            if(n>0){if(a[n-1].v<ve)ve=a[n-1].v;gap=a[n-1].x-VLEN;dv=ve-a[n-1].v;}
            if(gap>=2.0+ve*T){insert_at(n,0.0,ve,next_main_av,t,gap,dv);qm--;next_main_av=U()<p;}
        }
        if(qr>0&&t-last_merge>=1.5){
            /* largest feasible slot inside the merge zone */
            double best=-1,bx=0,bv=0;int bi=-1;
            for(int i=0;i<=n;i++){                 /* slot between leader a[i-1] and follower a[i] */
                double lead_x=i>0?a[i-1].x:1e9,lead_v=i>0?a[i-1].v:25;
                double fol_x=i<n?a[i].x:-1e9,fol_v=i<n?a[i].v:0;
                if(lead_x<MZ0)break;if(fol_x>MZ1)continue;
                double vm=lead_v<25?lead_v:25;
                double hi=lead_x-VLEN-(2.0+0.5*vm),lo=fol_x+VLEN+(2.0+0.5*fol_v);
                if(hi>MZ1)hi=MZ1;if(lo<MZ0)lo=MZ0;
                if(hi-lo>best){best=hi-lo;bx=0.5*(hi+lo);bv=vm;bi=i;}
            }
            if(best>=0){
                double gap=bi>0?a[bi-1].x-bx-VLEN:1e6,dv=bi>0?bv-a[bi-1].v:0;
                insert_at(bi,bx,bv,next_ramp_av,t,gap,dv);qr--;next_ramp_av=U()<p;last_merge=t;
            }
        }

        /* ---- fault arrivals ---- */
        if(on){
            for(int i=0;i<n;i++){Veh*c=&a[i];
                if(c->ft&&t>=c->fu)c->ft=0;
                if(c->ft)continue;
                if(c->av){if(!dist_mode&&U()<(1-rho)*lam_a/3600.0*DT)av_fault(c,U()<brake_share?F_BRAKE:F_BLIND,t);}
                else if(U()<LAMBDA_H/3600.0*DT){c->ft=F_DISTRACT;c->fu=t+1.0+2.0*U();hf++;}
            }
            if(U()<trig_rate*DT&&ntrig<MAXTRIG){
                trig_loc[ntrig]=100+U()*(ROAD-200);trig_end[ntrig]=t+TP;
                trig_type[ntrig]=U()<0.5?F_BRAKE:F_BLIND;trig_vendor[ntrig]=(int)(U()*K);ntrig++;
            }
            for(int k=0;k<ntrig;)if(t>=trig_end[k]){ntrig--;trig_loc[k]=trig_loc[ntrig];trig_end[k]=trig_end[ntrig];
                trig_type[k]=trig_type[ntrig];trig_vendor[k]=trig_vendor[ntrig];}else k++;
        }

        /* ---- accelerations ---- */
        for(int i=0;i<n;i++){Veh*c=&a[i];
            double gap=1e6,dv=0;
            if(i>0){gap=a[i-1].x-c->x-VLEN;dv=c->v-a[i-1].v;}
            double gnow=gap,dnow=dv;
            double v0=30,T,am,b=2.0,s0=2.0,A;
            if(c->av){T=1.0;am=1.5;}else{T=1.5;am=1.2;gap=c->hg[hidx];dv=c->hd[hidx];}
            c->hg[hidx]=gnow;c->hd[hidx]=dnow;        /* overwrite the slot just read */
            if(gap<0.1)gap=0.1;
            double fr=1-pow(c->v/v0,4);
            double ss=s0+fmax(0,c->v*T+c->v*dv/(2*sqrt(am*b)));
            A=am*(fr-(ss/gap)*(ss/gap));
            if(!c->av)A+=0.3*G();
            if(c->ft==F_BRAKE)A=-4.0;else if(c->ft==F_BLIND)A=am*fr;else if(c->ft==F_DISTRACT)A=0.0;
            if(A<-BMAX)A=-BMAX;
            acc[i]=A;
        }
        for(int i=0;i<n;i++){Veh*c=&a[i];xprev[i]=c->x;
            double vn=c->v+acc[i]*DT;if(vn<0)vn=0;c->x+=0.5*(c->v+vn)*DT;c->v=vn;}
        /* ---- independent faults per distance (dist_mode 1: lam_a is per AV-km) ---- */
        if(on&&dist_mode)for(int i=0;i<n;i++){Veh*c=&a[i];if(!c->av||c->ft)continue;
            if(U()<(1-rho)*lam_a*(c->x-xprev[i])/1000.0)av_fault(c,U()<brake_share?F_BRAKE:F_BLIND,t);}
        /* ---- hotspot exposure ---- */
        if(ntrig>0)for(int i=0;i<n;i++){Veh*c=&a[i];if(!c->av||c->ft)continue;
            for(int k=0;k<ntrig;k++)if(xprev[i]<=trig_loc[k]&&trig_loc[k]<c->x&&c->vendor==trig_vendor[k]&&U()<Q){
                av_fault(c,trig_type[k],t);break;}
        }
        /* ---- crashes and conflicts ---- */
        for(int i=1;i<n;i++){Veh*c=&a[i];
            double gap=a[i-1].x-c->x-VLEN,dv=c->v-a[i-1].v;
            if(gap<=0){
                if(on&&t>=c->refr){if(crashes<MAXCRASH)crash_t[crashes]=t;crashes++;if(c->av)crashes_av++;}
                c->x=a[i-1].x-VLEN-1.0;if(c->v>a[i-1].v)c->v=a[i-1].v;c->refr=t+5.0;c->ft=0;
            }else if(on&&dv>0&&gap/dv<1.5)tet+=DT;
        }
        if(on){for(int i=0;i<n;i++){vsum+=a[i].v;if(a[i].av){avsec+=DT;avkm+=(a[i].x-xprev[i])/1000.0;}}vehsec+=n*DT;}
        /* ---- exits ---- */
        int out=0;while(out<n&&a[out].x>ROAD){if(on){exits++;ttsum+=t-a[out].tin;}out++;}
        if(out){memmove(&a[0],&a[out],(size_t)(n-out)*sizeof(Veh));n-=out;}
        step++;t=step*DT;
    }
    long maxpile=0,j=0,nc=crashes<MAXCRASH?crashes:MAXCRASH;
    for(long i=0;i<nc;i++){while(crash_t[i]-crash_t[j]>30.0)j++;if(i-j+1>maxpile)maxpile=i-j+1;}
    printf("%.2f,%.2f,%llu,%.0f,%.0f,%d,%.2f,%ld,%ld,%.1f,%.3f,%ld,%ld,%ld,%ld,%.1f,%.1f,%ld,%ld,%.2f,%.2f,%d,%.2f\n",
        p,rho,(unsigned long long)seed,qmain,qramp,K,vehsec/3600,crashes,crashes_av,tet,vsum/(vehsec/DT),
        avf,avf_brake,hf,maxpile,exits/hours,exits?ttsum/exits:0,qm,qr,veq,avsec/3600,dist_mode,avkm);
    return 0;
}
