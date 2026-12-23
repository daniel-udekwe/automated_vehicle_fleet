/* Correlated-failure microsimulation, version 3: two-lane open road with on-ramp.
 *
 * Same traffic model as road2.c (IDM, MOBIL, merging, human delay, noise and lapses,
 * AV phantom brakes, missed detections and fail-safe stops, location hotspots), with:
 *  - separate random-number streams: arrivals, vehicle types, and two streams per
 *    vehicle (behaviour, faults), so that two runs with the same seed are identical
 *    until an injected fault makes them diverge (common random numbers);
 *  - injection modes for rare-event estimation: one hotspot, or one independent fault,
 *    placed at a given time; the paired run without it gives attributable crashes;
 *  - a wreckage crash model: crashed vehicles brake to rest and stay in the lane as
 *    obstacles for a clearance time; later collisions with them are secondary crashes;
 *  - every model constant as a key=value argument (for sensitivity analysis).
 *
 * Build: gcc -O3 -march=native -o road3 road3.c -lm
 * Run:   ./road3 key=value ...   (see the defaults in main(); unknown keys are an error)
 *
 * Modes (inj=):
 *   0  no AV faults (background traffic with human lapses)
 *   1  one hotspot at t_inj, x_inj (random if <0), lasting TP s, failure probability Q per passing AV
 *      of model 0, type hs_type (1 phantom brake, 2 missed detection, 0 random), lanes hs_lane
 *      (-1 both, 0 right, 1 left, 9 random: both with probability hs_both, else one lane)
 *   2  one independent fault: the first AV to pass x_inj after t_inj in the chosen lane(s) fails
 *   3  continuous: Poisson hotspots (rho=1) or independent per-km faults (rho=0) at lam_a,
 *      as in road2.c with dist_mode 1
 * In modes 0-2 the run ends at t_inj + TP + win; crashes are counted from t_inj on.
 * In mode 3 the run lasts warm + hours*3600 s; crashes are counted after warm.
 *
 * Output: one CSV line (see HEADER below; print it with header=1).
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
#define MAXDELAY 31
#define MAXV 4000
#define MAXTRIG 512
#define MAXCRASH 200000

typedef struct{uint64_t a,b;}Rng;
static uint64_t sm(uint64_t*x){uint64_t z=(*x+=0x9E3779B97F4A7C15ULL);z=(z^(z>>30))*0xBF58476D1CE4E5B9ULL;z=(z^(z>>27))*0x94D049BB133111EBULL;return z^(z>>31);}
static void rseed(Rng*r,uint64_t s1,uint64_t s2){uint64_t x=s1*0x632BE59BD9B4E019ULL+s2;r->a=sm(&x);r->b=sm(&x);if(!r->a&&!r->b)r->a=1;}
static uint64_t rn(Rng*r){uint64_t p=r->a,b=r->b;r->a=b;p^=p<<23;r->b=p^b^(p>>17)^(b>>26);return r->b+b;}
static double U(Rng*r){return (rn(r)>>11)*(1.0/9007199254740992.0);}
static double G(Rng*r){double u=U(r)+1e-300,w=U(r);return sqrt(-2*log(u))*cos(6.283185307179586*w);}

enum{F_NONE=0,F_BRAKE=1,F_BLIND=2,F_DISTRACT=3,F_STOP=4};
typedef struct{double x,v,fu,refr,tin,next_lc,wreck_until,hg[MAXDELAY+1],hd[MAXDELAY+1];int lane,av,vendor,ft,alive,id,wreck,hsfault;Rng rb,rf;}Veh;
static Veh a[MAXV];static int n=0,next_id=0;

/* ---- parameters ---- */
static double P_p=0.8,P_qmain=3400,P_qramp=500,P_lamh=2.0,P_lapmin=1.0,P_lapmax=3.0,P_hdelay=0.6,P_hT=1.5,P_aT=1.0,
  P_ham=1.2,P_aam=1.5,P_b=2.0,P_s0=2.0,P_v0=30.0,P_hnoise=0.3,P_hbmax=8.0,P_abmax=8.0,
  P_pbdec=4.0,P_pbmin=1.0,P_pbmax=2.0,P_mdmin=1.0,P_mdmax=3.0,P_stopmin=10,P_stopmax=30,
  P_tinj=900,P_xinj=-1,P_TP=120,P_Q=0.8,P_hsboth=0.5,P_win=600,P_tclear=900,P_wdec=6.0,
  P_warm=400,P_hours=2,P_lama=0.4,P_rho=1,P_brakeshare=0.5,P_link_t=30,P_link_x=300,P_rate_scale=1.0;
static int P_inj=1,P_hstype=0,P_hslane=9,P_K=1,P_crash=0,P_faultmode=0,P_header=0;static uint64_t P_seed=1;
static const char*P_clog=0;
#define NPAR 48
static struct{const char*k;double*d;int*i;}PT[]={
 {"p",&P_p,0},{"qmain",&P_qmain,0},{"qramp",&P_qramp,0},{"lamh",&P_lamh,0},{"lapmin",&P_lapmin,0},{"lapmax",&P_lapmax,0},
 {"hdelay",&P_hdelay,0},{"hT",&P_hT,0},{"aT",&P_aT,0},{"ham",&P_ham,0},{"aam",&P_aam,0},{"b",&P_b,0},{"s0",&P_s0,0},{"v0",&P_v0,0},
 {"hnoise",&P_hnoise,0},{"hbmax",&P_hbmax,0},{"abmax",&P_abmax,0},{"pbdec",&P_pbdec,0},{"pbmin",&P_pbmin,0},{"pbmax",&P_pbmax,0},
 {"mdmin",&P_mdmin,0},{"mdmax",&P_mdmax,0},{"stopmin",&P_stopmin,0},{"stopmax",&P_stopmax,0},{"tinj",&P_tinj,0},{"xinj",&P_xinj,0},
 {"TP",&P_TP,0},{"Q",&P_Q,0},{"hsboth",&P_hsboth,0},{"win",&P_win,0},{"tclear",&P_tclear,0},{"wdec",&P_wdec,0},{"warm",&P_warm,0},
 {"hours",&P_hours,0},{"lama",&P_lama,0},{"rho",&P_rho,0},{"brakeshare",&P_brakeshare,0},{"link_t",&P_link_t,0},{"link_x",&P_link_x,0},
 {"rate_scale",&P_rate_scale,0},
 {"inj",0,&P_inj},{"hstype",0,&P_hstype},{"hslane",0,&P_hslane},{"K",0,&P_K},{"crash",0,&P_crash},{"faultmode",0,&P_faultmode},{"header",0,&P_header},
 {0,0,0}};
static int DEL;  /* human delay in steps */

static double idm(int av,double v,double gap,double dv){
    double T=av?P_aT:P_hT,am=av?P_aam:P_ham;
    if(gap<0.1)gap=0.1;
    double ss=P_s0+fmax(0,v*T+v*dv/(2*sqrt(am*P_b)));
    double A=am*(1-pow(v/P_v0,4)-(ss/gap)*(ss/gap));
    double bm=av?P_abmax:P_hbmax;return A<-bm?-bm:A;
}
static int nb(int i,int lane,int dir){for(int j=i+dir;j>=0&&j<n;j+=dir)if(a[j].alive&&a[j].lane==lane)return j;return -1;}
static long avf=0,avf_brake=0,hf=0,inj_faults=0;
static void av_fault(Veh*c,int type,double t,int from_inj){
    if(P_faultmode==1)type=F_STOP;else if(P_faultmode==2)type=F_BRAKE;else if(P_faultmode==3)type=F_BLIND;
    c->ft=type;Rng*r=&c->rf;
    c->fu=t+(type==F_STOP?P_stopmin+(P_stopmax-P_stopmin)*U(r):type==F_BRAKE?P_pbmin+(P_pbmax-P_pbmin)*U(r):P_mdmin+(P_mdmax-P_mdmin)*U(r));
    c->hsfault=from_inj;avf++;if(type==F_BRAKE)avf_brake++;if(from_inj)inj_faults++;
}
static void add_vehicle(double x,double v,int lane,int av,double t,double gap,double dv){
    if(n>=MAXV){fprintf(stderr,"too many vehicles\n");exit(2);}
    Veh*c=&a[n++];memset(c,0,sizeof(Veh));c->x=x;c->v=v;c->lane=lane;c->av=av;c->id=next_id++;
    rseed(&c->rb,P_seed,1000003ULL*c->id+1);rseed(&c->rf,P_seed,1000003ULL*c->id+2);
    c->vendor=(int)(U(&c->rb)*P_K);c->tin=t;c->next_lc=t+3;c->alive=1;
    for(int k=0;k<=DEL;k++){c->hg[k]=gap;c->hd[k]=dv;}
}
static void set_hist(Veh*c,double gap,double dv){for(int k=0;k<=DEL;k++){c->hg[k]=gap;c->hd[k]=dv;}}
static void rel(int f,int l,double*gap,double*dv){if(l<0){*gap=1e6;*dv=0;}else{*gap=a[l].x-a[f].x-VLEN;*dv=a[f].v-a[l].v;}}

static double crash_t[MAXCRASH],crash_x[MAXCRASH],crash_dv[MAXCRASH];static int crash_sec[MAXCRASH],crash_avf[MAXCRASH],ev_parent[MAXCRASH],ev_size[MAXCRASH];
static int ev_find(int i){while(ev_parent[i]!=i){ev_parent[i]=ev_parent[ev_parent[i]];i=ev_parent[i];}return i;}

/* ---- simulation state (everything a snapshot must hold) ---- */
typedef struct{Veh a[MAXV];int n,next_id;Rng rarr,rtyp,rev;long qm,qr;int nma,nra;long step;double t;
    double trig_loc[MAXTRIG],trig_end[MAXTRIG];int trig_type[MAXTRIG],trig_vendor[MAXTRIG],trig_lane[MAXTRIG],ntrig;}Snap;
static Rng rarr,rtyp,rev;static long qm=0,qr=0;static int nma,nra;static long step=0;static double t=0;
static double trig_loc[MAXTRIG],trig_end[MAXTRIG];static int trig_type[MAXTRIG],trig_vendor[MAXTRIG],trig_lane[MAXTRIG],ntrig=0;
static Snap snap;
static void save(void){memcpy(snap.a,a,sizeof(Veh)*n);snap.n=n;snap.next_id=next_id;snap.rarr=rarr;snap.rtyp=rtyp;snap.rev=rev;snap.qm=qm;snap.qr=qr;snap.nma=nma;snap.nra=nra;snap.step=step;snap.t=t;
    memcpy(snap.trig_loc,trig_loc,sizeof trig_loc);memcpy(snap.trig_end,trig_end,sizeof trig_end);memcpy(snap.trig_type,trig_type,sizeof trig_type);memcpy(snap.trig_vendor,trig_vendor,sizeof trig_vendor);memcpy(snap.trig_lane,trig_lane,sizeof trig_lane);snap.ntrig=ntrig;}
static void restore(void){memcpy(a,snap.a,sizeof(Veh)*snap.n);n=snap.n;next_id=snap.next_id;rarr=snap.rarr;rtyp=snap.rtyp;rev=snap.rev;qm=snap.qm;qr=snap.qr;nma=snap.nma;nra=snap.nra;step=snap.step;t=snap.t;
    memcpy(trig_loc,snap.trig_loc,sizeof trig_loc);memcpy(trig_end,snap.trig_end,sizeof trig_end);memcpy(trig_type,snap.trig_type,sizeof trig_type);memcpy(trig_vendor,snap.trig_vendor,sizeof trig_vendor);memcpy(trig_lane,snap.trig_lane,sizeof trig_lane);ntrig=snap.ntrig;}

/* ---- counters of one measured interval ---- */
static long crashes,crashes_av,crashes_avfault,secondary,exits,hotspots;static double vsum,vehsec,avkm,ttsum,dvsum;
static void reset_counts(void){crashes=crashes_av=crashes_avfault=secondary=exits=hotspots=0;vsum=vehsec=avkm=ttsum=dvsum=0;avf=avf_brake=hf=inj_faults=0;}
/* ---- injection / fault-process state ---- */
static int cur_inj=0,inj_done=0,hstype_used=0,hslane_used=0;static double x_inj=0;
static double veq_sum=0,veq=25,trig_rate=0;static long veq_n=0;static int armed=0;
static FILE*clog=0;static FILE*trj=0;   /* optional trajectory log (env RD3_TRAJ), see main() */
static double acc_[MAXV],xprev[MAXV];static int lead[MAXV];

static void sim_step(double T0){
    int hidx=step%(DEL+1),on=t>=T0;
    if(cur_inj==3&&on&&!armed){armed=1;veq=veq_n?veq_sum/veq_n:25;
        trig_rate=P_rate_scale*P_K*P_rho*(P_lama/3600.0)*(ROAD/veq)/(P_TP*P_Q*(P_hsboth+(1-P_hsboth)*0.5));}
    if(cur_inj==3&&!on&&t>=T0-100){for(int i=0;i<n;i++)veq_sum+=a[i].v;veq_n+=n;}
    for(int i=1;i<n;i++){if(a[i].x>a[i-1].x){Veh tmp=a[i];int j=i-1;while(j>=0&&a[j].x<tmp.x){a[j+1]=a[j];j--;}a[j+1]=tmp;}}
    /* demand */
    if(U(&rarr)<P_qmain/3600.0*DT)qm++;
    if(U(&rarr)<P_qramp/3600.0*DT)qr++;
    if(qm>0){
        double T=nma?P_aT:P_hT,bestgap=-1,bv=0,bg=0,bd=0;int bl=-1;
        for(int l=0;l<2;l++){int j=-1;for(int k=n-1;k>=0;k--)if(a[k].lane==l){j=k;break;}
            double ve=28,gap=1e6;if(j>=0){if(a[j].v<ve)ve=a[j].v;gap=a[j].x-VLEN;}
            if(gap>=P_s0+ve*T&&gap>bestgap){bestgap=gap;bl=l;bv=ve;bg=gap;bd=j>=0?ve-a[j].v:0;}}
        if(bl>=0){add_vehicle(0.0,bv,bl,nma,t,bg,bd);qm--;nma=U(&rtyp)<P_p;}
    }
    if(qr>0){
        double gap=MZ1-MZ0-2.0,vl=0;for(int k=0;k<n;k++)if(a[k].lane==2&&a[k].x-MZ0-VLEN<gap){gap=a[k].x-MZ0-VLEN;vl=a[k].v;}
        double ve=gap>4.0?sqrt(vl*vl+2*1.5*(gap-4.0)):0;if(ve>20)ve=20;
        if(gap>=4.0){add_vehicle(MZ0,ve,2,nra,t,gap,ve-vl);qr--;nra=U(&rtyp)<P_p;
            int j=n-1;Veh tmp=a[j];while(j>0&&a[j-1].x<tmp.x){a[j]=a[j-1];j--;}a[j]=tmp;}
    }
    /* faults: expiry, human lapses, hotspots */
    for(int i=0;i<n;i++){Veh*c=&a[i];if(c->wreck)continue;
        if(c->ft&&t>=c->fu)c->ft=0;
        if(c->ft)continue;
        if(!c->av&&U(&c->rb)<P_lamh/3600.0*DT){c->ft=F_DISTRACT;c->fu=t+P_lapmin+(P_lapmax-P_lapmin)*U(&c->rb);if(on)hf++;}
    }
    if(on&&cur_inj==1&&!inj_done){inj_done=1;trig_loc[0]=x_inj;trig_end[0]=t+P_TP;trig_type[0]=hstype_used;trig_vendor[0]=0;trig_lane[0]=hslane_used;ntrig=1;hotspots=1;}
    if(on&&cur_inj==3&&P_rho>0&&U(&rev)<trig_rate*DT&&ntrig<MAXTRIG){
        trig_loc[ntrig]=100+U(&rev)*(ROAD-200);trig_end[ntrig]=t+P_TP;trig_type[ntrig]=P_hstype?P_hstype:(U(&rev)<0.5?F_BRAKE:F_BLIND);
        trig_vendor[ntrig]=(int)(U(&rev)*P_K);trig_lane[ntrig]=U(&rev)<P_hsboth?-1:(U(&rev)<0.5?0:1);ntrig++;hotspots++;}
    for(int k=0;k<ntrig;)if(t>=trig_end[k]){ntrig--;trig_loc[k]=trig_loc[ntrig];trig_end[k]=trig_end[ntrig];
        trig_type[k]=trig_type[ntrig];trig_vendor[k]=trig_vendor[ntrig];trig_lane[k]=trig_lane[ntrig];}else k++;
    /* lane changes */
    for(int i=0;i<n;i++){Veh*c=&a[i];
        if(c->ft||c->wreck)continue;
        if(c->lane==2){
            int nl=nb(i,0,-1),nf=nb(i,0,+1);double g1,d1,g2=1e6,d2=0;
            rel(i,nl,&g1,&d1);if(nf>=0){g2=c->x-a[nf].x-VLEN;d2=a[nf].v-c->v;}
            if(g1<1.0||g2<1.0)continue;
            double urg=(c->x-MZ0)/(MZ1-MZ0);if(urg<0)urg=0;if(urg>1)urg=1;double bs=2.0+3.0*urg;
            double mine=idm(c->av,c->v,g1,d1),theirs=nf>=0?idm(a[nf].av,a[nf].v,g2,d2):0;
            if(mine>=-bs&&theirs>=-bs){c->lane=0;c->next_lc=t+3;set_hist(c,g1,d1);if(nf>=0)set_hist(&a[nf],g2,d2);}
            continue;}
        if(t<c->next_lc||(step+c->id)%10)continue;
        int tl=1-c->lane;
        int ol=nb(i,c->lane,-1),of=nb(i,c->lane,+1),nl=nb(i,tl,-1),nf=nb(i,tl,+1);
        double g0,d0,g1,d1;rel(i,ol,&g0,&d0);rel(i,nl,&g1,&d1);
        double g2=1e6,d2=0;if(nf>=0){g2=c->x-a[nf].x-VLEN;d2=a[nf].v-c->v;}
        if(g1<2.0||g2<2.0)continue;
        double a_old=idm(c->av,c->v,g0,d0),a_new=idm(c->av,c->v,g1,d1);
        double nf_after=0,nf_before=0,of_after=0,of_before=0;
        if(nf>=0&&!a[nf].wreck){double gg,dd;rel(nf,nl,&gg,&dd);nf_before=idm(a[nf].av,a[nf].v,gg,dd);nf_after=idm(a[nf].av,a[nf].v,g2,d2);}
        if(nf_after<-2.0)continue;
        if(of>=0&&!a[of].wreck){double gg,dd;rel(of,i,&gg,&dd);of_before=idm(a[of].av,a[of].v,gg,dd);rel(of,ol,&gg,&dd);of_after=idm(a[of].av,a[of].v,gg,dd);}
        double thr=0.2+(tl==1?0.1:-0.1);
        if(c->lane==0&&c->x>MZ0-200&&c->x<MZ1)thr=0.0;
        if(a_new-a_old+0.2*((nf_after-nf_before)+(of_after-of_before))>thr){c->lane=tl;c->next_lc=t+3;set_hist(c,g1,d1);}
    }
    /* accelerations */
    for(int i=0;i<n;i++){Veh*c=&a[i];
        int l=nb(i,c->lane,-1);lead[i]=l;
        if(c->wreck){acc_[i]=-P_wdec;continue;}
        double gap,dv;rel(i,l,&gap,&dv);
        if(c->lane==2){double gw=MZ1-c->x-2.0;if(gw<gap){gap=gw;dv=c->v;}}
        double gnow=gap,dnow=dv;
        if(!c->av){gap=c->hg[hidx];dv=c->hd[hidx];}
        c->hg[hidx]=gnow;c->hd[hidx]=dnow;
        double A=idm(c->av,c->v,gap,dv);
        if(c->lane==2){int tl0=nb(i,0,-1);if(tl0>=0){double g,d;rel(i,tl0,&g,&d);double As=idm(c->av,c->v,g,d);if(As<-2.0)As=-2.0;if(As<A)A=As;}}
        else if(c->lane==0&&c->x>MZ0-60&&c->x<MZ1){int r=nb(i,2,-1);if(r>=0&&a[r].x-c->x<50.0){double g,d;rel(i,r,&g,&d);double Ay=idm(c->av,c->v,g,d);if(Ay<-2.0)Ay=-2.0;if(Ay<A)A=Ay;}}
        if(!c->av)A+=P_hnoise*G(&c->rb);
        if(c->ft==F_BRAKE)A=-P_pbdec;else if(c->ft==F_STOP)A=-4.0;
        else if(c->ft==F_BLIND)A=(c->av?P_aam:P_ham)*(1-pow(c->v/P_v0,4));else if(c->ft==F_DISTRACT)A=0.0;
        double bm=c->av?P_abmax:P_hbmax;if(A<-bm)A=-bm;
        acc_[i]=A;
    }
    for(int i=0;i<n;i++){Veh*c=&a[i];xprev[i]=c->x;
        double vn=c->v+acc_[i]*DT;if(vn<0)vn=0;c->x+=0.5*(c->v+vn)*DT;c->v=vn;
        if(c->lane==2&&c->x>MZ1-2.0){c->x=MZ1-2.0;c->v=0;}}
    /* injected single fault / continuous independent faults per km */
    if(on&&cur_inj==2&&!inj_done)for(int i=0;i<n;i++){Veh*c=&a[i];if(!c->av||c->ft||c->wreck)continue;int ln=c->lane==2?0:c->lane;
        if(xprev[i]<=x_inj&&x_inj<c->x&&(hslane_used<0||hslane_used==ln)){av_fault(c,hstype_used,t,1);inj_done=1;break;}}
    if(on&&cur_inj==3&&P_rho<1)for(int i=0;i<n;i++){Veh*c=&a[i];if(!c->av||c->ft||c->wreck)continue;
        if(U(&c->rf)<(1-P_rho)*P_lama*(c->x-xprev[i])/1000.0)av_fault(c,U(&c->rf)<P_brakeshare?F_BRAKE:F_BLIND,t,0);}
    /* hotspot exposure */
    if(ntrig>0)for(int i=0;i<n;i++){Veh*c=&a[i];if(!c->av||c->ft||c->wreck)continue;int ln=c->lane==2?0:c->lane;
        for(int k=0;k<ntrig;k++)if(xprev[i]<=trig_loc[k]&&trig_loc[k]<c->x&&c->vendor==trig_vendor[k]&&(trig_lane[k]<0||trig_lane[k]==ln)){
            if(U(&c->rf)<P_Q){av_fault(c,trig_type[k],t,cur_inj==1);}break;}}
    /* collisions */
    for(int i=0;i<n;i++){Veh*c=&a[i];int l=lead[i];if(l<0||!c->alive||!a[l].alive||a[l].lane!=c->lane)continue;
        double gap=a[l].x-c->x-VLEN,dv=c->v-a[l].v;
        if(gap>0)continue;
        if(P_crash==2&&c->wreck&&a[l].wreck){c->x=a[l].x-VLEN;if(c->v>a[l].v)c->v=a[l].v;continue;}
        int sec=a[l].wreck||c->wreck;
        if(on&&(P_crash!=1||t>=c->refr)){
            if(crashes<MAXCRASH){crash_t[crashes]=t;crash_x[crashes]=c->x;crash_dv[crashes]=dv>0?dv:0;crash_sec[crashes]=sec;crash_avf[crashes]=c->av&&c->ft;}
            if(clog)fprintf(clog,"%.1f,%.1f,%d,%d,%d,%d,%d,%.2f,%d\n",t,c->x,c->lane,c->id,a[l].id,c->av,c->ft,dv,sec);
            crashes++;if(c->av)crashes_av++;if(c->av&&c->ft)crashes_avfault++;if(sec)secondary++;dvsum+=dv>0?dv:0;}
        if(P_crash==0){c->alive=0;a[l].alive=0;}
        else if(P_crash==1){c->x=a[l].x-VLEN-1.0;if(c->v>a[l].v)c->v=a[l].v;c->refr=t+5.0;c->ft=0;}
        else{c->x=a[l].x-VLEN;double vm=0.5*(c->v+a[l].v);a[l].v=fmax(a[l].v,vm);c->v=fmin(c->v,a[l].v);
            if(!c->wreck){c->wreck=1;c->wreck_until=t+P_tclear;c->ft=0;}
            if(!a[l].wreck){a[l].wreck=1;a[l].wreck_until=t+P_tclear;a[l].ft=0;}}
    }
    if(P_crash==2)for(int i=0;i<n;i++)if(a[i].wreck&&t>=a[i].wreck_until&&a[i].v<=0)a[i].alive=0;
    if(on){for(int i=0;i<n;i++){if(a[i].wreck)continue;vsum+=a[i].v;vehsec+=DT;if(a[i].av)avkm+=(a[i].x-xprev[i])/1000.0;}}
    int w=0;
    for(int i=0;i<n;i++){if(a[i].x>ROAD){if(on){exits++;ttsum+=t-a[i].tin;}continue;}if(!a[i].alive)continue;if(w!=i)a[w]=a[i];w++;}
    if(trj&&step%5==0)for(int i=0;i<n;i++)fprintf(trj,"%.1f,%d,%.1f,%d,%.2f,%d,%d,%d\n",t,a[i].id,a[i].x,a[i].lane,a[i].v,a[i].av,a[i].ft,a[i].wreck);
    n=w;step++;t=step*DT;
}

typedef struct{long nev,maxev,severe,ev3,ev5,pile3;}Ev;
static Ev events(void){
    Ev e={0};long nc=crashes<MAXCRASH?crashes:MAXCRASH;
    for(long i=0;i<nc;i++){ev_parent[i]=(int)i;ev_size[i]=0;if(crash_dv[i]>=8.0)e.severe++;}
    for(long i=0;i<nc;i++)for(long k=i-1;k>=0&&crash_t[i]-crash_t[k]<=P_link_t;k--)
        if(fabs(crash_x[i]-crash_x[k])<=P_link_x){int ra=ev_find((int)i),rb=ev_find((int)k);if(ra!=rb)ev_parent[ra]=rb;}
    for(long i=0;i<nc;i++)ev_size[ev_find((int)i)]++;
    for(long i=0;i<nc;i++)if(ev_size[i]>0){e.nev++;if(ev_size[i]>e.maxev)e.maxev=ev_size[i];if(ev_size[i]>=3){e.ev3++;e.pile3+=ev_size[i];}if(ev_size[i]>=5)e.ev5++;}
    return e;
}
#define STATS_HDR "veh_hours,av_km,crashes,crashes_av,crashes_avfault,secondary,pile3,ev3,ev5,max_event,severe,sum_dv,av_faults,inj_faults,human_lapses,mean_speed,events"
static void print_stats(const char*sep){Ev e=events();
    printf("%.3f,%.3f,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%.2f,%ld,%ld,%ld,%.3f,%ld%s",vehsec/3600,avkm,crashes,crashes_av,crashes_avfault,secondary,e.pile3,e.ev3,e.ev5,e.maxev,e.severe,dvsum,avf,inj_faults,hf,vehsec>0?vsum/(vehsec/DT):0,e.nev,sep);}

int main(int argc,char**argv){
    int P_snaps=0,P_branches=1;double P_spacing=900;
    for(int k=1;k<argc;k++){char*e=strchr(argv[k],'=');if(!e){fprintf(stderr,"bad arg %s\n",argv[k]);return 1;}*e=0;const char*v=e+1;int found=0;
        if(!strcmp(argv[k],"seed")){P_seed=strtoull(v,0,10);found=1;}
        else if(!strcmp(argv[k],"clog")){P_clog=v;found=1;}
        else if(!strcmp(argv[k],"snaps")){P_snaps=atoi(v);found=1;}
        else if(!strcmp(argv[k],"branches")){P_branches=atoi(v);found=1;}
        else if(!strcmp(argv[k],"spacing")){P_spacing=atof(v);found=1;}
        else for(int j=0;PT[j].k;j++)if(!strcmp(PT[j].k,argv[k])){if(PT[j].d)*PT[j].d=atof(v);else *PT[j].i=atoi(v);found=1;break;}
        if(!found){fprintf(stderr,"unknown key %s\n",argv[k]);return 1;}}
    if(P_header==1){printf("inj,seed,p,qmain,K,crash,TP,Q,hstype,hslane_used,x_inj,lama,rho,veh_hours,av_km,crashes,crashes_av,secondary,pile3,ev3,ev5,max_event,severe,sum_dv,av_faults,inj_faults,hotspots,human_lapses,mean_speed,travel_time,events,first_crash_t\n");return 0;}
    if(P_header==2){printf("seed,snap,branch,t_inj,x_inj,hstype,hslane,");
        const char*h=STATS_HDR;char buf[1024];strcpy(buf,h);char*tok=strtok(buf,",");int first=1;
        while(tok){printf("%si_%s",first?"":",",tok);first=0;tok=strtok(0,",");}strcpy(buf,h);tok=strtok(buf,",");
        while(tok){printf(",b_%s",tok);tok=strtok(0,",");}printf("\n");return 0;}
    DEL=(int)lround(P_hdelay/DT);if(DEL>MAXDELAY)DEL=MAXDELAY;
    rseed(&rarr,P_seed,11);rseed(&rtyp,P_seed,12);rseed(&rev,P_seed,13);
    clog=P_clog?fopen(P_clog,"w"):0;
    nma=U(&rtyp)<P_p;nra=U(&rtyp)<P_p;
    if(P_snaps>0){   /* branching: one base trajectory, paired injections from snapshots */
        double tw=P_TP+P_win;cur_inj=0;
        for(int k=0;k<P_snaps;k++){
            double tk=P_tinj+k*P_spacing;
            while(t<tk-1e-9)sim_step(1e18);
            save();
            reset_counts();cur_inj=0;
            if(getenv("RD3_TRAJ")&&atoi(getenv("RD3_TRAJ_SNAP"))==k){char fn[512];snprintf(fn,sizeof fn,"%s_base.csv",getenv("RD3_TRAJ"));trj=fopen(fn,"w");snprintf(fn,sizeof fn,"%s_base_crashes.csv",getenv("RD3_TRAJ"));clog=fopen(fn,"w");}
            while(t<tk+tw-1e-9)sim_step(tk);
            if(trj){fclose(trj);trj=0;if(clog){fclose(clog);clog=0;}}
            static char bline[4096];{ /* capture base stats */
                fflush(stdout);char*buf=0;size_t len=0;FILE*m=open_memstream(&buf,&len);FILE*o=stdout;stdout=m;print_stats("");fflush(m);stdout=o;fclose(m);strcpy(bline,buf);free(buf);}
            for(int m=0;m<P_branches;m++){
                restore();Rng ri;rseed(&ri,P_seed,100000ULL+1000ULL*k+m);
                x_inj=P_xinj>=0?P_xinj:100+U(&ri)*(ROAD-200);hstype_used=P_hstype?P_hstype:(U(&ri)<0.5?F_BRAKE:F_BLIND);
                hslane_used=P_hslane;if(hslane_used==9)hslane_used=U(&ri)<P_hsboth?-1:(U(&ri)<0.5?0:1);
                reset_counts();cur_inj=P_inj;inj_done=0;ntrig=0;
                if(getenv("RD3_TRAJ")&&atoi(getenv("RD3_TRAJ_SNAP"))==k&&atoi(getenv("RD3_TRAJ_BRANCH"))==m){char fn[512];snprintf(fn,sizeof fn,"%s_inj.csv",getenv("RD3_TRAJ"));trj=fopen(fn,"w");snprintf(fn,sizeof fn,"%s_inj_crashes.csv",getenv("RD3_TRAJ"));clog=fopen(fn,"w");}
                while(t<tk+tw-1e-9)sim_step(tk);
                if(trj){fclose(trj);trj=0;if(clog){fclose(clog);clog=0;}}
                printf("%llu,%d,%d,%.1f,%.1f,%d,%d,",(unsigned long long)P_seed,k,m,tk,x_inj,hstype_used,hslane_used);print_stats(",");printf("%s\n",bline);
            }
            restore();cur_inj=0;ntrig=0;
        }
        if(clog)fclose(clog);
        return 0;
    }
    /* single-run modes (0-3) */
    double T0,T_end;
    if(P_inj==3){T0=P_warm;T_end=P_warm+P_hours*3600;}else{T0=P_tinj;T_end=P_tinj+P_TP+P_win;}
    x_inj=P_xinj>=0?P_xinj:100+U(&rev)*(ROAD-200);hstype_used=P_hstype?P_hstype:(U(&rev)<0.5?F_BRAKE:F_BLIND);
    hslane_used=P_hslane;if(hslane_used==9)hslane_used=U(&rev)<P_hsboth?-1:(U(&rev)<0.5?0:1);
    cur_inj=P_inj;reset_counts();
    while(t<T_end)sim_step(T0);
    if(clog)fclose(clog);
    Ev e=events();long nc=crashes<MAXCRASH?crashes:MAXCRASH;
    printf("%d,%llu,%.2f,%.0f,%d,%d,%.0f,%.4f,%d,%d,%.1f,%.4f,%.2f,%.3f,%.3f,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%.2f,%ld,%ld,%ld,%ld,%.3f,%.2f,%ld,%.1f\n",
        P_inj,(unsigned long long)P_seed,P_p,P_qmain,P_K,P_crash,P_TP,P_Q,hstype_used,hslane_used,x_inj,P_lama,P_rho,vehsec/3600,avkm,crashes,crashes_av,secondary,
        e.pile3,e.ev3,e.ev5,e.maxev,e.severe,dvsum,avf,inj_faults,hotspots,hf,vehsec>0?vsum/(vehsec/DT):0,exits?ttsum/exits:0,e.nev,nc?crash_t[0]:-1.0);
    return 0;
}
