#include "karto_sdk/Mapper.h"
#include <cstdio>
#include <cmath>
#include <fstream>
#include <cstring>
using namespace karto;
int main(int c,char**v){ int every=1; double trav=.3,sd=.5,sm=.1,dv=.5,av=1.0,md=.5,ma=.9; bool verbose=false; double thr=12; int step=1; double an=.349;
 for(int i=1;i<c;i++){ double x; if(sscanf(v[i],"trav=%lf",&x)==1)trav=x; if(sscanf(v[i],"dim=%lf",&x)==1)sd=x; if(sscanf(v[i],"smear=%lf",&x)==1)sm=x; if(sscanf(v[i],"dv=%lf",&x)==1)dv=x; if(sscanf(v[i],"av=%lf",&x)==1)av=x; if(sscanf(v[i],"md=%lf",&x)==1)md=x; if(sscanf(v[i],"ma=%lf",&x)==1)ma=x; if(sscanf(v[i],"thr=%lf",&x)==1)thr=x; if(sscanf(v[i],"step=%lf",&x)==1)step=x; if(sscanf(v[i],"an=%lf",&x)==1)an=x; if(!strcmp(v[i],"v"))verbose=true;}
 int N=3200/step; auto*l=LaserRangeFinder::CreateLaserRangeFinder(LaserRangeFinder_Custom,Name("L")); l->SetOffsetPose(Pose2(0,0,0)); l->SetMinimumRange(.05); l->SetMaximumRange(13); l->SetMinimumAngle(-M_PI); double inc=2*M_PI/N; l->SetMaximumAngle(-M_PI+inc*(N-1)); l->SetAngularResolution(inc); l->SetIs360Laser(false); l->SetRangeThreshold(thr);
 Dataset ds; ds.Add(l); Mapper m; m.setParamUseScanMatching(true); m.setParamUseScanBarycenter(true); m.setParamMinimumTravelDistance(trav); m.setParamMinimumTravelHeading(.3); m.setParamScanBufferSize(10); m.setParamScanBufferMaximumScanDistance(10); m.setParamDoLoopClosing(false); m.setParamLoopMatchMinimumChainSize(100000);
 m.setParamCorrelationSearchSpaceDimension(sd); m.setParamCorrelationSearchSpaceResolution(.01); m.setParamCorrelationSearchSpaceSmearDeviation(sm); m.setParamDistanceVariancePenalty(dv); m.setParamAngleVariancePenalty(av); m.setParamFineSearchAngleOffset(.00349); m.setParamCoarseSearchAngleOffset(an); m.setParamCoarseAngleResolution(.0349); m.setParamMinimumAnglePenalty(ma); m.setParamMinimumDistancePenalty(md); m.setParamUseResponseExpansion(true);
 std::ifstream f("scans.bin",std::ios::binary); std::vector<double> b(3204); double se=0,mx=0; int n=0; Pose2 pg; bool first=true; Pose2 pc; double st=0,sm2=0;
 while(f.read((char*)b.data(),3204*8)){ std::vector<kt_double> r(N); for(int i=0;i<N;i++)r[i]=b[4+i*step]; auto*s=new LocalizedRangeScan(l->GetName(),r); Pose2 o(b[1],b[2],b[3]); s->SetOdometricPose(o); s->SetCorrectedPose(o); if(!m.Process(s)){delete s;continue;} Pose2 c2=s->GetCorrectedPose(); double e=std::hypot(c2.GetX()-b[1],c2.GetY()-b[2]),a=math::NormalizeAngle(c2.GetHeading()-b[3]); se+=e; mx=std::max(mx,e); n++;
  if(verbose&&n<25) printf("%d t=%.1f 정답(%.2f %.2f %.1f) 결과(%.2f %.2f %.1f) 오차 %.3f %.2f도\n",n,b[0],b[1],b[2],b[3]*57.3,c2.GetX(),c2.GetY(),c2.GetHeading()*57.3,e,a*57.3);}
 printf("점 %d 평균 %.3f 최대 %.3f\n",n,se/n,mx);}
