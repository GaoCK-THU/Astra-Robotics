// Modal contact model including membrane, cavity, plate,
// shell, wire and coil equations. The 18 DoF arm supplies position and
// velocity directly, replacing the free striker from the audio renderer.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

constexpr int M=144, H=64, S=16, Nw=20, Ns=7, W=Nw*Ns, P=24;
constexpr double PI=3.14159265358979323846;
using Modes=std::array<double,M>;
using Row=std::array<double,P>;
struct Mode { double freq,mass,decay,lr,li,rr,ri,wa,wb; };
struct Wire {
  double mass,tensionPerDx,drag,gap,stiffness,dashpot,area,coilMass,coilK,coilDrag;
  Row phi;
};
struct Output {
  double x,u,y,w,F,dotGap,du,dv,wireF,wireCount,wireFlow,energy,L,R;
};
struct Shape {double root,order,phase,scale;};
struct Instrument{
  double dt,radius,hertz,loss,wireL,wireR,linear,cubic;
  bool wires,plate;
  Modes q{},v{},acc{},force{},K{},inv{},damp{},lr{},li{},rr{},ri{},weight{},strutA{},strutB{},m{};
  std::array<Shape,M> mode{};
  std::array<Wire,W> law{};
  std::array<double,W> wirePos{},wireVel{},wireAcc{},coilPos{},coilVel{},coilAcc{};
  Modes phi{},dx{},dz{};
  double grad[H]={},stretchK[2]={};
  void read(std::istream& in,double step){
    dt=step;
    in>>plate>>wires>>radius>>hertz>>loss>>wireL>>wireR>>linear>>cubic;
    for(int j=0;j<M;j++){
      Mode b;
      in>>b.freq>>b.mass>>b.decay>>b.lr>>b.li>>b.rr>>b.ri>>b.wa>>b.wb;
      const double w=2*std::sin(PI*b.freq*dt)/dt;
      m[j]=b.mass;inv[j]=1/m[j];
      K[j]=w*w*m[j];damp[j]=2*b.decay*m[j];
      lr[j]=b.lr;li[j]=b.li*w;rr[j]=b.rr;ri[j]=b.ri*w;
      strutA[j]=b.wa;strutB[j]=b.wb;
      weight[j]=j<2*H && !plate ? std::min(1.,std::pow(160./b.freq,.95)) : 0.;
    }
    if(wires)for(auto &a:law){
      in>>a.mass>>a.tensionPerDx>>a.drag>>a.gap>>a.stiffness>>a.dashpot>>a.area>>a.coilMass>>a.coilK>>a.coilDrag;
      for(auto& x:a.phi)in>>x;
    }
    for(int j=0;j<(plate?M:H);j++){
      auto& b=mode[j];in>>b.root>>b.order>>b.phase>>b.scale;
    }
    if(!plate){
      in>>stretchK[0]>>stretchK[1];
      for(auto& x:grad)in>>x;
    }
    if(!in)throw std::runtime_error("incomplete modal coefficients");
  }
  // Shape value and exact spatial derivatives at the CURRENT strike point.
  // This is important for sliding motion. Partial derivatives feed the
  // velocity of the contact gap and the body's generalized reaction.
  bool basis(double a,double b){
    const double r=std::max(1e-10,std::hypot(a,b)/radius);
    if(r>=1.) {phi.fill(0.);dx.fill(0.);dz.fill(0.);return false;}
    double theta=std::atan2(b,a);
    double cs=std::cos(theta),sn=std::sin(theta);
    for(int j=0;j<(plate?M:H);j++){
      const auto& modej=mode[j];
      double arg=r*modej.root;
      double y,dr;
      if(plate){
        double env=std::exp(-24*r);
        y=std::sin(arg)*(1-env);
        dr=modej.root*std::cos(arg)*(1-env)+24*env*std::sin(arg);
      }else{
        int l=int(modej.order);
        y=::jn(l,arg)/modej.scale;
        dr=y*l/r-modej.root*::jn(l+1,arg)/modej.scale;
      }
      double angle=modej.order*theta+modej.phase;
      double c=std::cos(angle);
      double freq=-modej.order*y*std::sin(angle)/r;
      phi[j]=y*c;
      dx[j]=(dr*c*cs-freq*sn)/radius;
      dz[j]=(dr*c*sn+freq*cs)/radius;
    }
    return true;
  }
  Output advance(double a,double b,double x,double Va,double Vb,double u,bool linked){
    bool inside=linked && basis(a,b);
    double surface=0,speed=0,pA=0,pB=0,strain=0,du=0,dv=0;
    for(int j=0;j<M;j++){
      surface+=q[j]*phi[j];speed+=v[j]*phi[j];
      du+=q[j]*dx[j];dv+=q[j]*dz[j];
      pA+=strutA[j]*q[j];pB+=strutB[j]*q[j];
      strain+=weight[j]*q[j]*q[j];
    }
    double penetration=std::max(0.,x-surface);
    double closing=u-speed-du*Va-dv*Vb;
    double F=inside?hertz*penetration*std::sqrt(penetration)*std::max(0.,1.+loss*closing):0.;
    // Energy-derived coupling. Plate struts represent geometric nonlinearity.
    // Membrane stretching changes tension as the amplitude rises.
    // Uniform biaxial membrane stretching from the area increase.
    // V_extra = E*h/(16*A*(1-nu)) * (sum |grad(phi)|^2 * q^2)^2.
    // Keeps the arm-driven heads finite for higher reflected inertias.
    double tension[2]={},extraEnergy=0.;
    if(!plate){
      for(int h=0;h<2;h++){
        for(int i=0;i<H;i++)tension[h]+=grad[i]*q[h*H+i]*q[h*H+i];
        extraEnergy+=.25*stretchK[h]*tension[h]*tension[h];tension[h]*=stretchK[h];
      }
    }
    for(int j=0;j<M;j++){
      force[j]=F*phi[j]-(K[j]+(j<2*H?tension[j/H]*grad[j%H]:0.))*q[j]-damp[j]*v[j];
    }
    if(plate){
      // V = k/2 (a.q + beta (b.q)^2)^2 + k/10 (b.q)^2
      const double A=linear*(pA+cubic*pB*pB);
      extraEnergy+=.5*A*(pA+cubic*pB*pB)+.1*linear*pB*pB;
      const double B=2*cubic*pB*A+.2*linear*pB;
      for(int j=0;j<M;j++)force[j]-=strutA[j]*A+strutB[j]*B;
    }else{
      // Rank-one elastic links from both skins into a shared shell.
      for(int j=0;j<H;j++){
        const int r=2*H+j%S;
        const double diff=strutA[j]*q[j]-strutA[j+H]*q[j+H]-strutB[j]*q[r];
        extraEnergy+=.5*diff*diff;
        force[j]-=strutA[j]*diff;
        force[j+H]+=strutA[j+H]*diff;
        force[r]+=strutB[j]*diff;
      }
      // Mean pressure chamber (low-rank air-spring approximation).
      double volume=0;
      for(int j=0;j<H;j++)volume+=strutB[j+H]*(q[j]-q[j+H]);
      extraEnergy+=.5*linear*volume*volume;
      for(int j=0;j<H;j++){
        const double g=linear*volume*strutB[j+H];
        force[j]-=g;
        force[j+H]+=g;
      }
    }
    double wirePressure=0,wireForce=0,wireEnergy=0;
    int wireCount=0;
    if(wires){
      for(int j=0;j<Nw;j++){
        bool touching=false;
        for(int s=0;s<Ns;s++){
          const int k=j*Ns+s;
          const auto& b=law[k];
          double skin=0,w=0;
          for(int a=0;a<P;a++){
            skin+=b.phi[a]*q[a+H];
            w+=b.phi[a]*v[a+H];
          }
          const double overlap=skin-wirePos[k]-coilPos[k]-b.gap;
          double Fc=0;
          if(overlap>0){
            Fc=std::max(0.,b.stiffness*overlap+b.dashpot*(w-wireVel[k]-coilVel[k]));
            for(int a=0;a<P;a++)force[H+a]-=Fc*b.phi[a];
            wireForce+=Fc; touching|=Fc>0;
          }
          const double left=s==0?0:wirePos[k-1],right=s==Ns-1?0:wirePos[k+1];
          wireAcc[k]=(Fc+b.tensionPerDx*(left+right-2*wirePos[k])-b.drag*wireVel[k])/b.mass;
          // Local spring reverberation of a curled strand. Reaction is shared by
          // the transverse string and the series coil compliance at this site.
          coilAcc[k]=(Fc-b.coilK*coilPos[k]-b.coilDrag*coilVel[k])/b.coilMass;
          wirePressure+=b.area*(wireAcc[k]+coilAcc[k]);
          wireEnergy+=.5*(b.coilMass*coilVel[k]*coilVel[k]+b.coilK*coilPos[k]*coilPos[k]);
          wireEnergy+=.5*b.mass*wireVel[k]*wireVel[k]+.5*b.tensionPerDx*(wirePos[k]-left)*(wirePos[k]-left);
          if(s==Ns-1)wireEnergy+=.5*b.tensionPerDx*wirePos[k]*wirePos[k];
          if(overlap>0)wireEnergy+=.5*b.stiffness*overlap*overlap;
        }
        wireCount+=touching;
      }
      for(int k=0;k<W;k++){wireVel[k]+=dt*wireAcc[k];wirePos[k]+=dt*wireVel[k];coilVel[k]+=dt*coilAcc[k];coilPos[k]+=dt*coilVel[k];}
    }
    double L=wireL*wirePressure,R=wireR*wirePressure,energy=wireEnergy+extraEnergy;
    for(int j=0;j<M;j++){
      acc[j]=force[j]*inv[j];
      const double midV=v[j]+.5*dt*acc[j];
      // For harmonic motion the quadrature of acceleration is -omega*v.
      L+=lr[j]*acc[j]-li[j]*midV;
      R+=rr[j]*acc[j]-ri[j]*midV;
      energy+=.5*(m[j]*midV*midV+K[j]*q[j]*q[j]);
      v[j]+=dt*acc[j];
      q[j]+=dt*v[j];
    }
    return {x,u,surface,speed,F,closing,du,dv,wireForce,double(wireCount),wirePressure,energy,L,R};
  }
};
