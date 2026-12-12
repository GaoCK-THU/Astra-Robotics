#pragma once
// 3D Newton-Euler balances, read at the same rigid-body integration step.
// Twelve samples per half millisecond. The four pads sense compression in a
// torque-balanced preloaded contact pair model. No recorded load is used.
struct Grip {
    double k[4]={7200,8400,6900,6100}, mass[4]={.049,.037,.032,.043};
    double x[4]={},v[4]={};
    double clampForce=34.;
    FILE* out=nullptr;
    void advance(mjModel* m,mjData* d,int head,RowData& log,double dt,int step){
        if(!out) out=fopen("hand.bin","wb");
        mj_rnePostConstraint(m,d);
        double arm[3]={},stick[3]={},moment[3]={};
        const int hand=m->geom_bodyid[head];
        double* wrist=d->xpos+3*hand;
        const double geomMass[]={.296,.048,.008};
        for(int j=0;j<3;++j){
            const int gid=head-2+j;
            double a[6],p[3],inertial[3],tau[3];
            mj_objectAcceleration(m,d,mjOBJ_GEOM,gid,a,0);
            mju_sub3(p,d->geom_xpos+3*gid,wrist);
            // MuJoCo local proper acceleration already subtracts gravity.
            mju_scl3(inertial,a+3,geomMass[j]);
            if(j==2) mju_subFrom3(inertial,log.reaction[1]);
            mju_addTo3(arm,inertial);
            if(j>0){
                mju_addTo3(stick,inertial);
                mju_cross(tau,p,inertial);
                mju_addTo3(moment,tau);
                // The rod's transverse inertia about its centre.
                if(j==1){
                    double unit[3],projection[3];
                    mju_copy3(unit,p);mju_normalize3(unit);
                    mju_addScl3(projection,a,unit,-mju_dot3(a,unit));
                    mju_addToScl3(moment,projection,.048*.361*.361/12.);
                }
            }
        }
        double torque[3],force[3];
        mju_mulMatTVec3(torque,d->xmat+9*hand,moment);
        mju_mulMatTVec3(force,d->xmat+9*hand,stick);
        // Each opposed normal pair has a 68 mm lever-arm separation.
        const double f[4]={force[2]*.5+torque[0]/.068,force[2]*.5-torque[0]/.068,
                         force[0]*.5-torque[2]/.068,force[0]*.5+torque[2]/.068};
        double row[8]={step*dt,log.hit[1].F,mju_norm3(stick),mju_norm3(arm)};
        for(int j=0;j<4;++j){
            if(!x[j] && !v[j]) x[j]=clampForce/k[j];
            double drive=max(0.,clampForce+f[j]);
            const double c=2.*.62*sqrt(k[j]*mass[j]);
            v[j]+=dt*(drive-k[j]*x[j]-c*v[j])/mass[j];
            x[j]+=dt*v[j];
            row[4+j]=max(0.,k[j]*x[j]);
        }
        if(step%8==0)fwrite(row,8,8,out);
    }
};
