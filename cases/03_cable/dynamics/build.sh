#!/bin/sh
# Linux static SDK. The release build must match the SDK headers.
set -eu
cd "$(dirname "$0")"
: "${PX_LIB:?Set PX_LIB to the PhysX release static library directory}"
if [ -z "${PX_INCLUDE:-}" ]; then
    : "${PHYSX_ROOT_DIR:?Set PHYSX_ROOT_DIR to the PhysX SDK directory containing include}"
    PX_INCLUDE="$PHYSX_ROOT_DIR/include"
fi
test -r "$PX_INCLUDE/PxPhysicsAPI.h" || { echo "Missing PxPhysicsAPI.h" >&2; exit 1; }
if [ -f "$PX_LIB/libPhysX_static.a" ]; then
    set -- "$PX_LIB"/libPhysX*_static.a
elif [ -f "$PX_LIB/libPhysX_static_64.a" ]; then
    set -- "$PX_LIB"/libPhysX*_static_64.a
else
    echo 'PX_LIB must contain libPhysX_static.a or libPhysX_static_64.a' >&2
    exit 1
fi
for solver in cable angular; do
    "${CXX:-c++}" -std=c++17 -O3 -DNDEBUG -DPX_PHYSX_STATIC_LIB \
        -I"$PX_INCLUDE" "$solver.cpp" -L"$PX_LIB" -Wl,--start-group \
        "$@" -Wl,--end-group -ldl -lrt -pthread -o "$solver"
done
