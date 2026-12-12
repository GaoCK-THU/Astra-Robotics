#pragma once
// 18-DoF rigid multibody + moving compliant contacts and all modes, SI units.
#include <mujoco/mujoco.h>
#include "modal.hpp"
#include <string>
using namespace std;
constexpr int Q=23,D=18,B=3;
using V=std::array<double,D>;
struct Frame {
  double pos[Q],vel[D],applied[D],tips[9];
};
struct RowData {
  double time;
  Output hit[B];
  double position[B][3],reaction[B][3],wrist[B];
  double q[Q],vel[D],input[D],returned[D];
  double impulseError,powerError,ncon;
};
static_assert(sizeof(RowData)==sizeof(double)*(1+14*B+7*B+Q+3*D+3));
