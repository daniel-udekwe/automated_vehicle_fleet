/* Correlated-failure microsimulation, version 2: two-lane open road with on-ramp.
 *
 * Geometry: 3 km, two mainline lanes (0 = right, 1 = left), open boundaries,
 *           acceleration lane (lane 2) from 1500 m to 1800 m feeding lane 0.
 * Car following: IDM; humans have a 0.6 s perception delay and acceleration noise.
 * Lane changes: MOBIL (discretionary, both lanes) and a mandatory merge from the
 *           acceleration lane whose accepted braking grows as the lane runs out.
 * Faults:   humans: lapses (coast, no perception) at LAMBDA_H per veh-h.
 *           AVs: phantom brake or blind (ignores leader), arriving either
 *           independently or at location "hotspots" (rho = share via hotspots).
 *           A hotspot lives TP seconds, covers both lanes with probability
 *           HS_BOTH (else one lane), and fails each passing AV of the affected
 *           model with probability Q.
 * Crashes:  crash_mode 0 (default): both vehicles are removed (as SUMO's
 *           collision.action=remove); impact speed difference is recorded.
 *           crash_mode 1: follower is reset 1 m behind the leader (old rule).
 *
 * Build: gcc -O3 -march=native -o road2 road2.c -lm
 * Run:   ./road2 p rho seed q_main q_ramp [hours] [K] [lam_a] [brake_share]
 *                         [TP] [Q] [crash_mode] [dist_mode] [human lapse rate /veh-h]
 *                         [fault mode] [crash log file or -] [hotspot rate scale] [lapse duration scale]
 *   dist_mode 1: independent AV faults arrive per distance travelled (lam_a is then
 *   faults per AV-km), giving them the same spatial distribution as hotspot faults.
 *   fault mode: 0 phantom brake or missed detection (default), 1 fail-safe stop,
 *   2 phantom brake only, 3 missed detection only. brake_share -1 keeps the default 0.5.
 *   hotspot rate scale multiplies the hotspot arrival rate (used to match fault counts
 *   across fleets of K models); lapse duration scale multiplies human lapse durations.
 * Optional logs (environment variables; they do not change the simulation):
 *   CF_FAULTLOG  AV fault starts: time,position,lane,type,vehicle id
 *   CF_HSLOG     hotspots: start time,position,type,lane (-1 both lanes)
 *   CF_CRASHLOG  crashes: time,position,lane,follower id,leader id,follower is AV,impact speed difference
 *   CF_TRAJ      trajectories every 0.5 s between CF_T0 and CF_T1: time,id,position,lane,speed,is AV,fault type
 * Output columns:
 *   p,rho,seed,q_main,q_ramp,K,lam_a,TP,Q,crash_mode,veh_hours,crashes,
 *   crashes_av_follower,sum_impact_dv,tet_s,mean_speed,av_faults,av_brake_faults,
 *   human_faults,max_pileup_30s,throughput_vph,mean_travel_time_s,end_queue_main,
 *   end_queue_ramp,veq,av_veh_hours,lane_changes,hotspots,dist_mode,lam_h,av_km,
 *   events,max_event_size,severe_crashes(impact>=8 m/s),events of size 1,2,...,7,8+
 *   (an event = crashes linked within 30 s and 300 m)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>

#define ROAD 3000.0
#define MZ0 1500.0
#define MZ1 1800.0
#define VLEN 5.0
#define DT 0.1
#define WARM 400.0
#define DELAY 6
#define MAXV 3000
#define MAXTRIG 256
#define MAXCRASH 400000
#define HS_BOTH 0.5
#define BMAX 8.0

typedef struct{double x,v,fu,refr,tin,next_lc,hg[DELAY+1],hd[DELAY+1];int lane,av,vendor,ft,alive,id;}Veh;
static Veh a[MAXV];static int n=0,next_id=0;      /* kept sorted by x, descending */
static double crash_t[MAXCRASH],crash_x[MAXCRASH],crash_dv[MAXCRASH];static int ev_parent[MAXCRASH],ev_size[MAXCRASH];
static int ev_find(int i){while(ev_parent[i]!=i){ev_parent[i]=ev_parent[ev_parent[i]];i=ev_parent[i];}return i;}
static uint64_t s[2];
static uint64_t rnd64(void){uint64_t p=s[0],b=s[1];s[0]=b;p^=p<<23;s[1]=p^b^(p>>17)^(b>>26);return s[1]+b;}
static double U(void){return (rnd64()>>11)*(1.0/9007199254740992.0);}
static double G(void){double u=U()+1e-300,w=U();return sqrt(-2*log(u))*cos(6.283185307179586*w);}
enum{F_NONE=0,F_BRAKE=1,F_BLIND=2,F_DISTRACT=3,F_STOP=4};
static int stop_mode=0;   /* AV fault mode: 0 mixed brake/blind; 1 fail-safe stop only; 2 phantom brake only; 3 blind only */
static double lapse_scale=1.0; /* multiplies the duration of human lapses */
static long avf=0,avf_brake=0,hf=0;static int K=1;
static FILE*flog=0;   /* optional fault log (env CF_FAULTLOG): time,position,lane,type,vehicle id */

static double idm(int av,double v,double gap,double dv){
    double T=av?1.0:1.5,am=av?1.5:1.2,b=2.0,s0=2.0;
    if(gap<0.1)gap=0.1;
    double ss=s0+fmax(0,v*T+v*dv/(2*sqrt(am*b)));
    double A=am*(1-pow(v/30.0,4)-(ss/gap)*(ss/gap));
    return A<-BMAX?-BMAX:A;
}
/* nearest vehicle ahead (dir=-1) or behind (dir=+1) of index i in a lane; -1 if none */
static int nb(int i,int lane,int dir){for(int j=i+dir;j>=0&&j<n;j+=dir)if(a[j].alive&&a[j].lane==lane)return j;return -1;}
static void av_fault(Veh*c,int type,double t){if(stop_mode==1)type=F_STOP;else if(stop_mode==2)type=F_BRAKE;else if(stop_mode==3)type=F_BLIND;if(flog)fprintf(flog,"%.1f,%.1f,%d,%d,%d\n",t,c->x,c->lane,type,c->id);c->ft=type;c->fu=t+(type==F_STOP?10.0+20.0*U():type==F_BRAKE?1.0+U():1.0+2.0*U());avf++;if(type==F_BRAKE)avf_brake++;}
static void add_vehicle(double x,double v,int lane,int av,double t,double gap,double dv){
    if(n>=MAXV){fprintf(stderr,"too many vehicles\n");exit(2);}
    Veh*c=&a[n++];c->x=x;c->v=v;c->lane=lane;c->av=av;c->vendor=(int)(U()*K);c->ft=0;c->fu=0;c->refr=0;c->tin=t;
    c->next_lc=t+3;c->alive=1;c->id=next_id++;for(int k=0;k<=DELAY;k++){c->hg[k]=gap;c->hd[k]=dv;}
}
static void set_hist(Veh*c,double gap,double dv){for(int k=0;k<=DELAY;k++){c->hg[k]=gap;c->hd[k]=dv;}}
/* gap and closing speed from follower f to leader l (l=-1: free road) */
static void rel(int f,int l,double*gap,double*dv){if(l<0){*gap=1e6;*dv=0;}else{*gap=a[l].x-a[f].x-VLEN;*dv=a[f].v-a[l].v;}}

int main(int argc,char**argv){
    if(argc<6){fprintf(stderr,"usage: p rho seed q_main q_ramp [hours] [K] [lam_a] [brake_share] [TP] [Q] [crash_mode]\n");return 1;}
    double p=atof(argv[1]),rho=atof(argv[2]);uint64_t seed=strtoull(argv[3],0,10);
    double qmain=atof(argv[4]),qramp=atof(argv[5]);
    double hours=argc>6?atof(argv[6]):2.0;if(argc>7)K=atoi(argv[7]);
    double lam_a=4.0,brake_share=0.5,TP=120.0,Q=0.8,LAMBDA_H=20.0;int crash_mode=0,dist_mode=0;
    if(argc>8&&atof(argv[8])>=0)lam_a=atof(argv[8]);
    if(argc>9&&atof(argv[9])>=0)brake_share=atof(argv[9]);
    if(argc>10)TP=atof(argv[10]);if(argc>11)Q=atof(argv[11]);if(argc>12)crash_mode=atoi(argv[12]);
    if(argc>13)dist_mode=atoi(argv[13]);if(argc>14)LAMBDA_H=atof(argv[14]);
    if(argc>15)stop_mode=atoi(argv[15]);const char*logpath=(argc>16&&argv[16][0]!='-')?argv[16]:0;
    double rate_scale=argc>17?atof(argv[17]):1.0;if(argc>18)lapse_scale=atof(argv[18]);
    s[0]=seed*0x9E3779B97F4A7C15ULL+12345;s[1]=seed^0xD1B54A32D192ED03ULL;for(int k=0;k<20;k++)rnd64();

    /* optional logs for figures, switched on by environment variables; they do not affect the simulation */
    if(getenv("CF_FAULTLOG"))flog=fopen(getenv("CF_FAULTLOG"),"w");
    FILE*hslog=getenv("CF_HSLOG")?fopen(getenv("CF_HSLOG"),"w"):0;      /* hotspots: start,position,type,lane */
    FILE*trj=getenv("CF_TRAJ")?fopen(getenv("CF_TRAJ"),"w"):0;        /* trajectories: time,id,position,lane,speed,av,fault */
    FILE*clog2=getenv("CF_CRASHLOG")?fopen(getenv("CF_CRASHLOG"),"w"):0; /* crashes: time,position,lane,follower id,leader id,follower av,dv */
    double trj0=getenv("CF_T0")?atof(getenv("CF_T0")):0,trj1=getenv("CF_T1")?atof(getenv("CF_T1")):-1;
    double trig_loc[MAXTRIG],trig_end[MAXTRIG];int trig_type[MAXTRIG],trig_vendor[MAXTRIG],trig_lane[MAXTRIG],ntrig=0;
    double T_end=WARM+hours*3600.0,t=0;long step=0,crashes=0,crashes_av=0,exits=0,lcs=0,hotspots=0;
    double tet=0,vsum=0,vehsec=0,avsec=0,ttsum=0,veq_sum=0,dvsum=0,avkm=0;long veq_n=0;
    double veq=25,trig_rate=0;int armed=0;
    long qm=0,qr=0;int next_main_av=U()<p,next_ramp_av=U()<p;
    static double acc[MAXV],xprev[MAXV];static int lead[MAXV];

    while(t<T_end){
        int hidx=step%(DELAY+1),on=t>=WARM;
        if(on&&!armed){armed=1;veq=veq_n?veq_sum/veq_n:25;
            trig_rate=rate_scale*K*rho*(lam_a/3600.0)*(ROAD/veq)/(TP*Q*(HS_BOTH+(1-HS_BOTH)*0.5));}
        if(!on&&t>=WARM-100){for(int i=0;i<n;i++)veq_sum+=a[i].v;veq_n+=n;}

        /* ---- keep array sorted by position (insertion sort, nearly sorted) ---- */
        for(int i=1;i<n;i++){if(a[i].x>a[i-1].x){Veh tmp=a[i];int j=i-1;while(j>=0&&a[j].x<tmp.x){a[j+1]=a[j];j--;}a[j+1]=tmp;}}

        /* ---- demand ---- */
        if(U()<qmain/3600.0*DT)qm++;
        if(U()<qramp/3600.0*DT)qr++;
        if(qm>0){
            double T=next_main_av?1.0:1.5,bestgap=-1,bv=0,bg=0,bd=0;int bl=-1;
            for(int l=0;l<2;l++){
                int j=-1;for(int k=n-1;k>=0;k--)if(a[k].lane==l){j=k;break;}
                double ve=28,gap=1e6;if(j>=0){if(a[j].v<ve)ve=a[j].v;gap=a[j].x-VLEN;}
                if(gap>=2.0+ve*T&&gap>bestgap){bestgap=gap;bl=l;bv=ve;bg=gap;bd=j>=0?ve-a[j].v:0;}
            }
            if(bl>=0){add_vehicle(0.0,bv,bl,next_main_av,t,bg,bd);qm--;next_main_av=U()<p;}
        }
        if(qr>0){
            double gap=MZ1-MZ0-2.0,vl=0;for(int k=0;k<n;k++)if(a[k].lane==2&&a[k].x-MZ0-VLEN<gap){gap=a[k].x-MZ0-VLEN;vl=a[k].v;}
            double ve=gap>4.0?sqrt(vl*vl+2*1.5*(gap-4.0)):0;if(ve>20)ve=20;
            if(gap>=4.0){add_vehicle(MZ0,ve,2,next_ramp_av,t,gap,ve-vl);qr--;next_ramp_av=U()<p;
                /* bubble the new vehicle into sorted position */
                int j=n-1;Veh tmp=a[j];while(j>0&&a[j-1].x<tmp.x){a[j]=a[j-1];j--;}a[j]=tmp;}
        }

        /* ---- fault arrivals ---- */
        if(on){
            for(int i=0;i<n;i++){Veh*c=&a[i];
                if(c->ft&&t>=c->fu)c->ft=0;
                if(c->ft)continue;
                if(c->av){if(!dist_mode&&U()<(1-rho)*lam_a/3600.0*DT)av_fault(c,U()<brake_share?F_BRAKE:F_BLIND,t);}
                else if(U()<LAMBDA_H/3600.0*DT){c->ft=F_DISTRACT;c->fu=t+lapse_scale*(1.0+2.0*U());hf++;}
            }
            if(U()<trig_rate*DT&&ntrig<MAXTRIG){
                trig_loc[ntrig]=100+U()*(ROAD-200);trig_end[ntrig]=t+TP;trig_type[ntrig]=U()<0.5?F_BRAKE:F_BLIND;
                trig_vendor[ntrig]=(int)(U()*K);trig_lane[ntrig]=U()<HS_BOTH?-1:(U()<0.5?0:1);
                if(hslog)fprintf(hslog,"%.1f,%.1f,%d,%d\n",t,trig_loc[ntrig],trig_type[ntrig],trig_lane[ntrig]);ntrig++;hotspots++;
            }
            for(int k=0;k<ntrig;)if(t>=trig_end[k]){ntrig--;trig_loc[k]=trig_loc[ntrig];trig_end[k]=trig_end[ntrig];
                trig_type[k]=trig_type[ntrig];trig_vendor[k]=trig_vendor[ntrig];trig_lane[k]=trig_lane[ntrig];}else k++;
        }

        /* ---- lane changes ---- */
        for(int i=0;i<n;i++){Veh*c=&a[i];
            if(c->ft)continue;
            if(c->lane==2){                               /* mandatory merge into lane 0 */
                int nl=nb(i,0,-1),nf=nb(i,0,+1);double g1,d1,g2=1e6,d2=0;
                rel(i,nl,&g1,&d1);if(nf>=0){g2=c->x-a[nf].x-VLEN;d2=a[nf].v-c->v;}
                if(g1<1.0||g2<1.0)continue;
                double urg=(c->x-MZ0)/(MZ1-MZ0);if(urg<0)urg=0;if(urg>1)urg=1;
                double bs=2.0+3.0*urg;
                double mine=idm(c->av,c->v,g1,d1),theirs=nf>=0?idm(a[nf].av,a[nf].v,g2,d2):0;
                if(mine>=-bs&&theirs>=-bs){c->lane=0;c->next_lc=t+3;set_hist(c,g1,d1);if(nf>=0)set_hist(&a[nf],g2,d2);if(on)lcs++;}
                continue;
            }
            if(t<c->next_lc||(step+c->id)%10)continue;    /* each driver reconsiders once per second */
            int tl=1-c->lane;
            int ol=nb(i,c->lane,-1),of=nb(i,c->lane,+1),nl=nb(i,tl,-1),nf=nb(i,tl,+1);
            double g0,d0,g1,d1;rel(i,ol,&g0,&d0);rel(i,nl,&g1,&d1);
            double g2=1e6,d2=0;if(nf>=0){g2=c->x-a[nf].x-VLEN;d2=a[nf].v-c->v;}
            if(g1<2.0||g2<2.0)continue;
            double a_old=idm(c->av,c->v,g0,d0),a_new=idm(c->av,c->v,g1,d1);
            double nf_after=0,nf_before=0,of_after=0,of_before=0;
            if(nf>=0){double gg,dd;rel(nf,nl,&gg,&dd);nf_before=idm(a[nf].av,a[nf].v,gg,dd);nf_after=idm(a[nf].av,a[nf].v,g2,d2);}
            if(nf_after<-2.0)continue;                     /* safety criterion */
            if(of>=0){double gg,dd;rel(of,i,&gg,&dd);of_before=idm(a[of].av,a[of].v,gg,dd);rel(of,ol,&gg,&dd);of_after=idm(a[of].av,a[of].v,gg,dd);}
            double thr=0.2+(tl==1?0.1:-0.1);               /* keep-right bias */
            if(c->lane==0&&c->x>MZ0-200&&c->x<MZ1)thr=0.0; /* make room for merging traffic */
            if(a_new-a_old+0.2*((nf_after-nf_before)+(of_after-of_before))>thr){
                c->lane=tl;c->next_lc=t+3;set_hist(c,g1,d1);if(on)lcs++;}
        }

        /* ---- accelerations ---- */
        for(int i=0;i<n;i++){Veh*c=&a[i];
            int l=nb(i,c->lane,-1);lead[i]=l;
            double gap,dv;rel(i,l,&gap,&dv);
            if(c->lane==2){double gw=MZ1-c->x-2.0;if(gw<gap){gap=gw;dv=c->v;}}   /* end of acceleration lane */
            double gnow=gap,dnow=dv;
            if(!c->av){gap=c->hg[hidx];dv=c->hd[hidx];}
            c->hg[hidx]=gnow;c->hd[hidx]=dnow;
            double A=idm(c->av,c->v,gap,dv);
            if(c->lane==2){                               /* match speed with the gap ahead in lane 0 */
                int tl0=nb(i,0,-1);if(tl0>=0){double g,d;rel(i,tl0,&g,&d);double As=idm(c->av,c->v,g,d);if(As<-2.0)As=-2.0;if(As<A)A=As;}
            }else if(c->lane==0&&c->x>MZ0-60&&c->x<MZ1){     /* cooperative yielding */
                int r=nb(i,2,-1);if(r>=0&&a[r].x-c->x<50.0){double g,d;rel(i,r,&g,&d);double Ay=idm(c->av,c->v,g,d);if(Ay<-2.0)Ay=-2.0;if(Ay<A)A=Ay;}
            }
            if(!c->av)A+=0.3*G();
            if(c->ft==F_BRAKE||c->ft==F_STOP)A=-4.0;else if(c->ft==F_BLIND)A=(c->av?1.5:1.2)*(1-pow(c->v/30.0,4));else if(c->ft==F_DISTRACT)A=0.0;
            if(A<-BMAX)A=-BMAX;
            acc[i]=A;
        }
        for(int i=0;i<n;i++){Veh*c=&a[i];xprev[i]=c->x;
            double vn=c->v+acc[i]*DT;if(vn<0)vn=0;c->x+=0.5*(c->v+vn)*DT;c->v=vn;
            if(c->lane==2&&c->x>MZ1-2.0){c->x=MZ1-2.0;c->v=0;}}
        /* ---- independent faults per distance travelled (dist_mode 1: lam_a is per AV-km) ---- */
        if(on&&dist_mode)for(int i=0;i<n;i++){Veh*c=&a[i];if(!c->av||c->ft)continue;
            if(U()<(1-rho)*lam_a*(c->x-xprev[i])/1000.0)av_fault(c,U()<brake_share?F_BRAKE:F_BLIND,t);}
        /* ---- hotspot exposure ---- */
        if(ntrig>0)for(int i=0;i<n;i++){Veh*c=&a[i];if(!c->av||c->ft)continue;
            int ln=c->lane==2?0:c->lane;
            for(int k=0;k<ntrig;k++)if(xprev[i]<=trig_loc[k]&&trig_loc[k]<c->x&&c->vendor==trig_vendor[k]
                &&(trig_lane[k]<0||trig_lane[k]==ln)&&U()<Q){av_fault(c,trig_type[k],t);break;}
        }
        /* ---- crashes and conflicts ---- */
        int dead=0;
        for(int i=0;i<n;i++){Veh*c=&a[i];int l=lead[i];if(l<0||a[l].lane!=c->lane)continue;
            double gap=a[l].x-c->x-VLEN,dv=c->v-a[l].v;
            if(gap<=0){
                if(clog2&&on&&c->alive)fprintf(clog2,"%.1f,%.1f,%d,%d,%d,%d,%.2f\n",t,c->x,c->lane,c->id,a[l].id,c->av,dv);
                if(crash_mode==0){
                    if(!c->alive)continue;
                    if(on){if(crashes<MAXCRASH){crash_t[crashes]=t;crash_x[crashes]=c->x;crash_dv[crashes]=dv>0?dv:0;}crashes++;if(c->av)crashes_av++;dvsum+=dv>0?dv:0;}
                    c->alive=0;a[l].alive=0;dead=1;
                }else{
                    if(on&&t>=c->refr){if(crashes<MAXCRASH){crash_t[crashes]=t;crash_x[crashes]=c->x;crash_dv[crashes]=dv>0?dv:0;}crashes++;if(c->av)crashes_av++;dvsum+=dv>0?dv:0;}
                    c->x=a[l].x-VLEN-1.0;if(c->v>a[l].v)c->v=a[l].v;c->refr=t+5.0;c->ft=0;
                }
            }else if(on&&dv>0&&gap/dv<1.5)tet+=DT;
        }
        if(on){for(int i=0;i<n;i++){vsum+=a[i].v;if(a[i].av){avsec+=DT;avkm+=(a[i].x-xprev[i])/1000.0;}}vehsec+=n*DT;}
        if(trj&&t>=trj0&&t<=trj1&&step%5==0)for(int i=0;i<n;i++)fprintf(trj,"%.1f,%d,%.1f,%d,%.2f,%d,%d\n",t,a[i].id,a[i].x,a[i].lane,a[i].v,a[i].av,a[i].ft);
        /* ---- exits and removals (stable compaction) ---- */
        int w=0;
        for(int i=0;i<n;i++){
            if(a[i].x>ROAD){if(on){exits++;ttsum+=t-a[i].tin;}continue;}
            if(!a[i].alive)continue;
            if(w!=i)a[w]=a[i];w++;
        }
        n=w;(void)dead;
        step++;t=step*DT;
    }
    if(flog)fclose(flog);if(hslog)fclose(hslog);if(trj)fclose(trj);if(clog2)fclose(clog2);
    long maxpile=0,j=0,nc=crashes<MAXCRASH?crashes:MAXCRASH;
    for(long i=0;i<nc;i++){while(crash_t[i]-crash_t[j]>30.0)j++;if(i-j+1>maxpile)maxpile=i-j+1;}
    if(logpath){FILE*f=fopen(logpath,"w");if(f){for(long i=0;i<nc;i++)fprintf(f,"%.1f,%.1f,%.2f\n",crash_t[i],crash_x[i],crash_dv[i]);fclose(f);}}
    /* crash events: single-linkage clusters of crashes within 30 s and 300 m */
    long hist[8]={0},nev=0,maxev=0,severe=0;
    for(long i=0;i<nc;i++){ev_parent[i]=(int)i;ev_size[i]=0;if(crash_dv[i]>=8.0)severe++;}
    for(long i=0;i<nc;i++)for(long k=i-1;k>=0&&crash_t[i]-crash_t[k]<=30.0;k--)
        if(fabs(crash_x[i]-crash_x[k])<=300.0){int ra=ev_find((int)i),rb=ev_find((int)k);if(ra!=rb)ev_parent[ra]=rb;}
    for(long i=0;i<nc;i++)ev_size[ev_find((int)i)]++;
    for(long i=0;i<nc;i++)if(ev_size[i]>0){nev++;if(ev_size[i]>maxev)maxev=ev_size[i];hist[ev_size[i]>8?7:ev_size[i]-1]++;}
    printf("%.2f,%.2f,%llu,%.0f,%.0f,%d,%.4f,%.0f,%.2f,%d,%.2f,%ld,%ld,%.1f,%.1f,%.3f,%ld,%ld,%ld,%ld,%.1f,%.1f,%ld,%ld,%.2f,%.2f,%ld,%ld,%d,%.1f,%.2f,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\n",
        p,rho,(unsigned long long)seed,qmain,qramp,K,lam_a,TP,Q,crash_mode,vehsec/3600,crashes,crashes_av,dvsum,tet,
        vsum/(vehsec/DT),avf,avf_brake,hf,maxpile,exits/hours,exits?ttsum/exits:0,qm,qr,veq,avsec/3600,lcs,hotspots,dist_mode,LAMBDA_H,avkm,nev,maxev,severe,hist[0],hist[1],hist[2],hist[3],hist[4],hist[5],hist[6],hist[7]);
    return 0;
}
