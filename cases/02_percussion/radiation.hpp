#pragma once
// Passive secondary radiators. No oscillator runs off a score or a clock.
// x'' + 2*loss*x' + omega^2*x = F/m, p = rho * area * x''/(2*pi*r).
// Integrate in mass-normalized coordinates. A projected area / effective
// mass includes mode shape overlap of the applied force and the aperture.
struct Aperture {
  static constexpr int maxN=860;
  int count=0;
  double a[maxN]{},b[maxN]{},L[maxN]{},R[maxN]{},q[maxN]{},old[maxN]{};
  void add(double hz,double loss,double areaMass,double dirL=1.,double dirR=1.,double distance=.4){
    int i=count++;
    if(i>=maxN)abort();
    double d=loss/192000,om=2*PI*hz/192000;
    a[i]=2*exp(-d)*cos(om)-2;
    b[i]=1-exp(-2*d);
    double moment=1.2*areaMass/(2*PI*distance)/(1.+d);
    L[i]=dirL*moment;
    R[i]=dirR*moment;
  }
  void radiate(double load,double (&p)[2]){
    double left=0,right=0;
    for(int i=0;i<count;++i){
       double x=q[i],u=old[i];
       // The stored q is m*x/dt^2, so the second difference is m*acc.
       double acc=load+a[i]*x+b[i]*u;
       old[i]=x;q[i]=2*x-u+acc;
       left+=L[i]*acc; right+=R[i]*acc;
    }
    p[0]+=left;p[1]+=right;
  }
};
struct Radiation{
  Aperture port[6];
  Radiation(){
    // Radiating vent and shell of the bass drum. First resonance is a
    // Helmholtz aperture of radius 7.8 cm and effective neck ~14 cm.
    const double portArea=PI*.078*.078,volume=PI*.293*.293*.430;
    const double helmholtz=343/(2*PI)*sqrt(portArea/(volume*.14));
    port[4].add(helmholtz,21,.122);
    port[4].add(172,46,.127);
    port[4].add(428,71,.147);
    port[4].add(739,40,.028);
    // Shell hoop, snare bed and stand. Flexure below the shell overtones.
    port[1].add(166,32,-.047);
    port[1].add(424,86,.142);
    port[1].add(473,71,-.143);
    port[1].add(617,33,.104);
    port[1].add(895,49,.090);
    port[2].add(113,15,.089);
    port[2].add(221,22,.028);
    port[2].add(466,24,.25);
    // Secondary bell and bow coordinates on continuous force inputs.
    port[0].add(222,2.25,.0095);
    port[0].add(427,39,.015);
    port[0].add(474,33,-.015);
    port[0].add(615,10,.005);
    port[0].add(736,3.85,.0076);
    port[3].add(475,56,.031);
    port[3].add(611,22,-.012);
    // Felt and stick flexure, with a short contact-side bell response.
    for(int j=0;j<36;++j){
       double z=cos(j*2.7), t=sin(1.67*j);
       port[5].add(4750+86*j+41*t,202.+65*t,.0125*z);
       port[1].add(1350+122*j+58*t,155.+67*t,.032*z);
       port[2].add(550+94*j+31*t,97.+49*t,.014*z);
       port[4].add(292+32*j+14*t,138.+69*t,.039*z);
    }
    // The upper plate of the closed hat also excites the lower
    // plate and clutch. Strong inter-plate dissipation limits sustain.
    for(int j=0;j<44;++j){
      double x=sin(2.73*j+cos(3.61*j));
      double f=1380+84*j+39*x;
      port[3].add(f,79+34*x,.006*x*pow(f/3500.,2),1+.29*x,1.-.29*x);
    }
    port[3].add(164,26,-.0092);
    port[3].add(739,21,.0063);
    port[4].add(219,36,.155);
    port[4].add(361,67,-.135);
    port[4].add(1127,62,.020);
    port[2].add(670,25,.186);
    port[2].add(834,32,.121);
    // Dense thin-plate modes beyond the sparse mechanical basis.
    // Weyl density is constant per Hz. Break circular symmetry with
    // deterministic detuning and scattered radiation around the rim.
    for(int i=0;i<2;i++){
      bool ride=!i;
      int size=ride?739:146;
      double rad=ride?.245:.174;
      double h=ride?.0013:.00111;
      double bend=sqrt(1.06e11*h*h/(12*8700*(1-.34*.34)));
      double density=PI*rad*rad/(2*bend);
      for(int j=0;j<size;j++){
         double m=j+.5+.44*sin(9.73*j+cos(1.62*j));
         // Small irregular departures from a regular plate. Each discrete
         // plate mode has its own static shape and detuning at construction.
         auto irregularity=[](unsigned seed){
           unsigned a=seed+0x9e3779b9u; a^=a>>16; a*=0x7feb352du;
           a^=a>>15; a*=0x846ca68bu; a^=a>>16;
           return double(a)/4294967296.;
         };
         if(ride)m=j+irregularity(3*j);
         double freq=830+(16500-830)*m/size;
         double ka=2*PI*freq*rad/343;
         double phi=2*PI*(.61803398875*j+.1*sin(j*5.17));
         double normal=sin(3.723*j+2.44*cos(5.7*j));
         if(ride)normal=cos(2*PI*irregularity(3*j+1));
         double room=cos(.025*ka*cos(phi));
         double side=sin(.025*ka*cos(phi));
         double radiation=sqrt(density*(16500-830)/size)/(8700*h);
         double efficiency=.00122+.021*pow(freq/16500.,1.8);
         double loss=ride?(1.36+freq*.000086):(49.+.0027*freq);
         if(ride){
           port[5].add(freq,loss,radiation*efficiency*normal*1.075);
           continue;
         }
         port[3].add(freq,loss,radiation*efficiency*normal*.058,
                     room+side,room-side);
      }
    }
  }
  void emit(const float p[][3],const double drive[5],double (&out)[6][2]){
    // Fixed, time-aligned equivalent pickup sensitivities, including
    // near-field spot coverage and off-axis rejection of the rear head.
    const double direct[]={2.1,.88,1.,3.4,.117};
    for(int k=0;k<5;k++){
      for(int ch=0;ch<2;ch++)out[k][ch]=direct[k]*p[k][ch];
      port[k].radiate(drive[k],out[k]);
    }
    out[5][0]=out[5][1]=0;
    port[5].radiate(drive[0],out[5]);
    // Pickup underneath the wires detects their actual volume acceleration.
    for(int ch=0;ch<2;ch++)out[1][ch]-=1.2/(2*PI*.132)*p[1][2];
  }
};
