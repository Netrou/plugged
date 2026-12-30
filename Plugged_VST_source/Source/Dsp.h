#pragma once
#include <cmath>
#include <vector>
#include <algorithm>
constexpr double PI = 3.14159265358979;
inline float db(float d) { return std::pow(10.f, d / 20.f); }

struct Biquad {
    double b0=1,b1=0,b2=0,a1=0,a2=0,z1[2]{},z2[2]{};
    // type: 0 passe-bas, 1 passe-haut, 2 cloche, 3 shelf grave, 4 shelf aigu
    void set(int type,double fs,double f,double q,double gain=0) {
        f=std::min(f,fs*0.45);
        double w=2*PI*f/fs,c=std::cos(w),al=std::sin(w)/(2*q),A=std::pow(10,gain/40),s=2*std::sqrt(A)*al,a0;
        if(type==0){b0=(1-c)/2;b1=1-c;b2=b0;a0=1+al;a1=-2*c;a2=1-al;}
        else if(type==1){b0=(1+c)/2;b1=-(1+c);b2=b0;a0=1+al;a1=-2*c;a2=1-al;}
        else if(type==2){b0=1+al*A;b1=-2*c;b2=1-al*A;a0=1+al/A;a1=-2*c;a2=1-al/A;}
        else { double k=type==3?1:-1;
            b0=A*((A+1)-k*(A-1)*c+s); b1=k*2*A*((A-1)-k*(A+1)*c); b2=A*((A+1)-k*(A-1)*c-s);
            a0=(A+1)+k*(A-1)*c+s; a1=-k*2*((A-1)+k*(A+1)*c); a2=(A+1)+k*(A-1)*c-s; }
        b0/=a0;b1/=a0;b2/=a0;a1/=a0;a2/=a0;
    }
    float run(float x,int ch){ double y=b0*x+z1[ch]; z1[ch]=b1*x-a1*y+z2[ch]; z2[ch]=b2*x-a2*y; return (float)y; }
};

struct Env {
    float v=0;
    float run(float x,float atkMs,float relMs,double fs){
        float c=std::exp(-1.f/(float)(0.001*(x>v?atkMs:relMs)*fs));
        return v=x+c*(v-x);
    }
};

// Autotune : detection par autocorrelation, decalage par sauts d'une periode
struct AutoTune {
    double fs=44100; std::vector<float> buf; int w=0,count=0;
    double period=200,ratio=1,target=1,delay=400,oldDelay=400; int fade=0,fadeLen=256;
    void prepare(double s){fs=s;buf.assign(1<<15,0);w=count=fade=0;period=200;ratio=target=1;delay=400;}
    float at(int back)const{return buf[(w-back)&32767];}
    float read(double d)const{int i=(int)d;float f=(float)(d-i);return at(i)*(1-f)+at(i+1)*f;}
    void analyse(int key,bool minor){
        int lo=(int)(fs/800),hi=(int)(fs/70),n=hi*2;
        std::vector<float> nd(hi+1,1.f); float sum=0; int best=0;
        for(int t=1;t<=hi;++t){ float d=0; for(int i=0;i<n;i+=2){float e=at(i)-at(i+t);d+=e*e;}
            sum+=d; nd[t]=sum>0?d*t/sum:1.f; }
        for(int t=lo;t<hi;++t) if(nd[t]<0.15f){ while(t+1<hi&&nd[t+1]<nd[t])++t; best=t; break; }
        if(!best){target=1;return;}
        double a=nd[best-1],b=nd[best],c=nd[best+1],den=a-2*b+c;
        period=best+(den!=0?0.5*(a-c)/den:0);
        double midi=69+12*std::log2(fs/period/440.0),note=midi,dist=99;
        static const int maj[7]={0,2,4,5,7,9,11},mn[7]={0,2,3,5,7,8,10};
        for(int m=(int)midi-3;m<=(int)midi+4;++m){ int pc=((m-key)%12+12)%12;
            for(int k=0;k<7;++k) if((minor?mn:maj)[k]==pc && std::abs(m-midi)<dist){dist=std::abs(m-midi);note=m;} }
        target=std::pow(2.0,(note-midi)/12.0);
    }
    float run(float x,int key,bool minor,float amount){
        buf[w]=x;
        if(++count>=256){count=0;analyse(key,minor);}
        double speed=1.0-std::exp(-1.0/(fs*(0.001+0.15*(1-amount)*(1-amount))));
        ratio+=(target-ratio)*speed;
        delay+=1.0-ratio; if(fade>0)oldDelay+=1.0-ratio;
        double minD=64,maxD=minD+2*period;
        if(fade==0&&(delay<minD||delay>maxD)){ oldDelay=delay; delay+=delay<minD?period:-period;
            fade=fadeLen=std::max(32,(int)(period*0.5)); }
        float y=read(std::max(1.0,delay));
        if(fade>0){float g=(float)fade/fadeLen; y=y*(1-g)+read(std::max(1.0,oldDelay))*g; --fade;}
        w=(w+1)&32767; return y;
    }
};

struct Delay {
    std::vector<float> b[2]; int w=0; Biquad hp,lp;
    void prepare(double fs){for(auto&v:b)v.assign((size_t)(fs*4)+1,0);w=0;hp={};lp={};}
    // spread : decale le temps du canal droit (effet stereo)
    void run(float*s,double fs,float ms,float fb,float hpf,float lpf,float dry,float wet,float spread,float vol){
        hp.set(1,fs,hpf,0.707); lp.set(0,fs,lpf,0.707); int n=(int)b[0].size();
        for(int c=0;c<2;++c){
            int d=std::clamp((int)(ms*0.001*fs*(c?1+0.12*spread:1)),1,n-1);
            float e=lp.run(hp.run(b[c][(w-d+n)%n],c),c);
            b[c][w]=s[c]+e*fb;
            s[c]=(s[c]*dry+e*wet)*vol;
        }
        w=(w+1)%n;
    }
};

struct Reverb {
    struct Line{std::vector<float>b;int i=0;float lp=0;}comb[2][8],ap[2][4];
    void prepare(double fs){
        const int c[8]={1116,1188,1277,1356,1422,1491,1557,1617},a[4]={556,441,341,225};
        for(int ch=0;ch<2;++ch){
            for(int k=0;k<8;++k)comb[ch][k]={std::vector<float>((size_t)((c[k]+23*ch)*fs/44100),0)};
            for(int k=0;k<4;++k)ap[ch][k]={std::vector<float>((size_t)((a[k]+23*ch)*fs/44100),0)};
        }
    }
    void run(float*s,float mix,float size,float tone){
        float in=(s[0]+s[1])*0.015f,fb=0.7f+0.28f*size,damp=0.8f-0.7f*tone;
        for(int ch=0;ch<2;++ch){ float out=0;
            for(auto&l:comb[ch]){float y=l.b[l.i];l.lp=y*(1-damp)+l.lp*damp;l.b[l.i]=in+l.lp*fb;l.i=(l.i+1)%(int)l.b.size();out+=y;}
            for(auto&l:ap[ch]){float y=l.b[l.i];l.b[l.i]=out+y*0.5f;l.i=(l.i+1)%(int)l.b.size();out=y-out;}
            s[ch]=s[ch]*(1-mix)+out*mix*3.f;
        }
    }
};
