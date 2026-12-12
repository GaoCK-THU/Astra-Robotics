#pragma once
// Time-domain room driven by the same two-channel modal radiation returned
// at each microstep. First-order virtual sources plus a passive diffuse tail.
#include "radiation.hpp"
struct Microphone {
  Radiation radiation;
  // A planar aperture with Gaussian sensitivity, pointed at the ride.
  // Each image has its own incidence angle. Integrating the reception
  // weights along the transverse axis reduces a planar disk to strips.
  // Precompute projected travel times for each projected strip.
  static constexpr int span=100;
  struct Route {int lag; double attenuation; int width=0; double weight[span+1]{};};
  float sources[6][2][2*8192]{};

  Route paths[6][2][7]{};
  static constexpr int Ndelay=8192;
  static constexpr int lengths[2][4]={{1511,1873,2089,2551},{1531,1913,2111,2593}};
  double memory[2][4][2600]{},decay[2][4]{};
  double taps[96]{},buffer[2][96]{},atten[2][4]{};
  Microphone(){
    double centers[6][3]={{-.576,1.00411,.243},{0,.679,-.003},{-.475,.692,-.069},{.498,.849,.018},{0,.313,.217},{-.576,1.00411,.243}};
    const double walls[6]={-3.7,3.7,0.,3.7,-1.8,4.};
    const double rho[6]={.42,.42,.58,.32,.43,.34};
    for(int ch=0;ch<2;++ch){
      double axis[3]{};
      for(int k=0;k<6;++k){
        double mic[]={k==5?0.:((ch?1.:-1.)*(k==0?0.125:.093)),1.4,1.5};
        double direct=0;
        for(int j=0;j<7;++j){
          double point[3],delta[3];mju_copy3(point,centers[k]);
          if(j){int axis=(j-1)/2;point[axis]=2*walls[j-1]-point[axis];}
          mju_sub3(delta,point,mic);
          double r=mju_norm3(delta);
          if(!j)direct=r;
          int steps=int(round(r*192000/343.));
          if(steps>=Ndelay)throw runtime_error("room delay too short");
          auto& rt=paths[k][ch][j];
          rt.lag=steps;rt.attenuation=j?rho[j-1]*direct/r:1.;
          if(!j){
            double aim[3];
            mju_sub3(aim,centers[0],mic);
            double len=mju_norm3(aim);
            for(int l=0;l<3;l++)axis[l]=aim[l]/len;
          }
          double cosA=0;
          for(int l=0;l<3;l++)cosA+=axis[l]*delta[l]/r;
          double sigma=.041*192000/343.*sqrt(fmax(0.,1.-cosA*cosA));
          rt.width=sigma<.1 ? 0:int(ceil(3.6*sigma));
          if(rt.width+3>span || steps<rt.width+3 || steps+rt.width+3>=Ndelay)throw runtime_error("invalid aperture");
          double sum=0.;
          for(int l=0;l<=rt.width;l++){
            rt.weight[l]=rt.width?exp(-.5*l*l/(sigma*sigma)):1.;
            sum+=rt.weight[l]*(l?2:1);
          }
          for(int l=0;l<=rt.width;l++)rt.weight[l]*=rt.attenuation/sum;
        }
      }
      for(int j=0;j<4;++j)decay[ch][j]=pow(.001,lengths[ch][j]/(48000.*2.5));
    }
    double sum=0;
    for(int i=0;i<96;++i){
      double x=i-47.5;
      taps[i]=sin(2*PI*20700/192000*x)/(PI*x)*(.5-.5*cos(2*PI*i/95));
      sum+=taps[i];
    }
    for(double& x:taps)x/=sum;
  }
  void step(int n,const float modal[][3],const double drive[5],FILE* audio){
    double p[6][2];radiation.emit(modal,drive,p);
    float y[2]={};
    for(int ch=0;ch<2;++ch){
      double recv=0.;
      for(int k=0;k<6;k++){
        auto* history=sources[k][ch];
        int now=n%Ndelay;
        history[now]=history[now+Ndelay]=p[k][ch];
        for(auto& r:paths[k][ch]){
          const float* x=history+now+Ndelay-r.lag;
          double z=x[0]*r.weight[0];
          double z1=0,z2=0,z3=0,z4=0;
          for(int i=1;i<=r.width;i+=4){
            z1+=(x[-i]+x[i])*r.weight[i];
            z2+=(x[-i-1]+x[i+1])*r.weight[i+1];
            z3+=(x[-i-2]+x[i+2])*r.weight[i+2];
            z4+=(x[-i-3]+x[i+3])*r.weight[i+3];
          }
          z+=(z1+z2)+(z3+z4);
          recv+=z;
        }
      }
      buffer[ch][n%96]=recv;
      if(n%4==3){
        double direct=0,tail=0;
        for(int i=0;i<96;++i)direct+=taps[i]*buffer[ch][(n+96-i)%96];
        for(int j=0;j<4;++j){
          auto& m=memory[ch][j][(n/4)%lengths[ch][j]];
          tail+=(j%2?-1.:1.)*m;
          atten[ch][j]+=.64*(m-atten[ch][j]);
          m=direct+decay[ch][j]*atten[ch][j];
        }
        y[ch]=float(direct+.082*tail);
      }
    }
    if(n%4==3)fwrite(y,4,2,audio);
  }
};
