#include <cstdio>
#include "Detector.h"
int main(){
    MotionDetector detector;float x,y,z;
    char line[256];
    while(fgets(line,sizeof(line),stdin)){
        if(line[0]=='R'){detector.reset();continue;}
        if(sscanf(line,"%f,%f,%f",&x,&y,&z)!=3)return 2;
        if(detector.add(x,y,z))printf("%.9g,%.9g,%.9g,%.9g,%u,%u\n",detector.features.dominantHz,detector.features.highBand,detector.features.axisDominance,detector.features.autocorrelation,unsigned(detector.windowPositive),unsigned(detector.active));
    }
}
