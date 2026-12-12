#!/usr/bin/env bash
set -euo pipefail
: "${PX_LIB:?Set PX_LIB to the PhysX 5.6.1 release library directory}"
if [[ -z "${PX_INCLUDE:-}" ]]; then
  : "${PHYSX_ROOT_DIR:?Set PHYSX_ROOT_DIR to the SDK directory containing include}"
  PX_INCLUDE="$PHYSX_ROOT_DIR/include"
fi
[[ -f "$PX_INCLUDE/PxPhysicsAPI.h" ]] || { echo "Missing PxPhysicsAPI.h" >&2; exit 1; }
if [[ "$(uname -s)" == Darwin && "$1" == loads/bags.cpp ]]; then
  "${CXX:-clang++}" -std=c++17 -O3 -DNDEBUG -DPX_PHYSX_STATIC_LIB \
    -DPX_SUPPORT_OMNI_PVD=0 -DPX_SUPPORT_PVD=0 -DDISABLE_CUDA_PHYSX -DPX_PUBLIC_RELEASE=1 \
    -ffp-contract=off -fno-rtti -isystem "$PX_INCLUDE" "$1" "$PX_LIB"/libPhysX*.a -o "$2"
  exit 0
fi
if [[ -f "$PX_LIB/libPhysX_static.a" ]]; then
  libraries=("$PX_LIB"/libPhysX*_static.a)
elif [[ -f "$PX_LIB/libPhysX_static_64.a" ]]; then
  libraries=("$PX_LIB"/libPhysX*_static_64.a)
else
  echo 'Missing release libraries in PX_LIB' >&2
  exit 1
fi
"${CXX:-g++}" -std=c++17 -O2 -DNDEBUG -DPX_PHYSX_STATIC_LIB \
  -I"$PX_INCLUDE" -I"${CUDA_HOME:-/usr/local/cuda}/include" "$1" -o "$2" \
  -Wl,--start-group "${libraries[@]}" -Wl,--end-group -pthread -ldl -lrt
