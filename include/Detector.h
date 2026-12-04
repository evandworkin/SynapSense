#pragma once
#include <cmath>
#include <cstdint>
struct MotionFeatures { float dominantHz=0, highBand=0, axisDominance=0, autocorrelation=0; };
// Port of the UEA simulated-motion rule tree, not a clinical classifier.
class MotionDetector {
public:
    static constexpr unsigned Window=64, Stride=16;
    MotionDetector() {
        constexpr float pi=3.14159265358979323846f;
        for(unsigned k=0;k<=Window/2;++k)for(unsigned i=0;i<Window;++i) {
            const float window=0.5f-0.5f*cosf(2*pi*i/(Window-1));
            cosTable[k][i]=window*cosf(2*pi*k*i/Window);
            sinTable[k][i]=window*sinf(2*pi*k*i/Window);
        }
    }
    MotionFeatures features;
    bool ready=false, windowPositive=false, active=false;
    unsigned streak=0;
    void reset() { index=filled=untilCheck=0; streak=0; ready=windowPositive=active=false; features=MotionFeatures{}; }
    bool add(float x,float y,float z) {
        if (!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)) { reset(); return false; }
        ring[index][0]=x;ring[index][1]=y;ring[index][2]=z;index=(index+1)%Window;
        if(filled<Window) { ++filled; if(filled<Window)return false; }
        else if(++untilCheck<Stride) return false;
        untilCheck=0; ready=true; analyze();
        windowPositive=classify(features);
        streak=windowPositive ? (streak<1000000 ? streak+1:streak) : 0;
        active=streak>=3;
        return true;
    }
    static bool classify(const MotionFeatures& f) {
        if(f.highBand<=0.4138996026288003f) {
            if(f.dominantHz<=0.875f) return f.highBand>0.09963342977411338f;
            return false;
        }
        if(f.axisDominance<=0.5443277571310933f) return f.autocorrelation<=0.8397165264488295f;
        return f.dominantHz>3.125f;
    }
private:
    float ring[Window][3]{};
    float cosTable[33][64],sinTable[33][64];
    unsigned index=0,filled=0,untilCheck=0;
    void analyze() {
        float a[Window][3], energy[3]={};
        constexpr float meanT=31.5f, varianceT=21840.0f;
        for(unsigned axis=0;axis<3;++axis) {
            float mean=0,slope=0;
            for(unsigned i=0;i<Window;++i) mean+=ring[(index+i)%Window][axis];
            mean/=Window;
            for(unsigned i=0;i<Window;++i) slope+=(float(i)-meanT)*ring[(index+i)%Window][axis];
            slope/=varianceT;
            for(unsigned i=0;i<Window;++i) {
                a[i][axis]=ring[(index+i)%Window][axis]-mean-slope*(float(i)-meanT);
                energy[axis]+=a[i][axis]*a[i][axis];
            }
        }
        float total=energy[0]+energy[1]+energy[2],maxEnergy=energy[0];
        for(unsigned axis=1;axis<3;++axis)if(energy[axis]>maxEnergy)maxEnergy=energy[axis];
        features.axisDominance=maxEnergy/fmaxf(total,1e-12f);
        float spectralTotal=0,high=0,peakPower=-1;unsigned peak=0;
        for(unsigned k=0;k<=Window/2;++k) {
            float p=0;
            for(unsigned axis=0;axis<3;++axis) {
                float real=0,imag=0;
                for(unsigned i=0;i<Window;++i) {
                    real+=a[i][axis]*cosTable[k][i];
                    imag-=a[i][axis]*sinTable[k][i];
                }
                p+=real*real+imag*imag;
            }
            if(k<2)p=0;
            spectralTotal+=p;
            if(k>=12&&k<=28)high+=p;
            if(p>peakPower){peakPower=p;peak=k;}
        }
        features.dominantHz=peak*0.25f;
        features.highBand=high/fmaxf(spectralTotal,1e-12f);
        features.autocorrelation=-1;
        for(unsigned lag=3;lag<=16;++lag) {
            float cross=0,e1=0,e2=0;
            for(unsigned i=0;i<Window-lag;++i)for(unsigned axis=0;axis<3;++axis) {
                float first=a[i][axis],second=a[i+lag][axis];
                cross+=first*second;e1+=first*first;e2+=second*second;
            }
            float corr=cross/fmaxf(sqrtf(e1*e2),1e-12f);
            if(corr>features.autocorrelation)features.autocorrelation=corr;
        }
    }
};
