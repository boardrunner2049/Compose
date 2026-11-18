#!/usr/bin/env bash
# Build ArduPilot SITL with CP Models vehicles linked in.
#
#   runtime/hosts/ardupilot/build.sh [VEHICLE...]
#
# VEHICLE is a configuration name (configs/VEHICLE.toml) or a TOML file: a
# vehicle configuration or a run file with [sitl] and [physics] (runspec.py).
# Default: quad hex rover plane rover_i2. Each becomes the SITL model
# `--model cpvehicle:NAME`. Every vehicle prepared so far (build/vehicle-interface)
# stays linked in. WAF_TARGETS selects the autopilots (default: copter rover plane).
#
# Steps, all idempotent:
#   0. ./setup.sh msl rumoca compose ardupilot venv: the pinned MSL, Rumoca,
#      fire-compose crates, ArduPilot and Python packages (build/venv, first on
#      PATH here), set up if missing;
#   1. third_party/ardupilot at its pinned upstream commit (git submodule);
#   2. the three ArduPilot hooks (hooks.patch: model table entry, --cpvehicle
#      waf option, link flags), GNSS and BMP280 extensions applied, and this
#      directory's simulator sources linked into libraries/SITL;
#   3. each configuration composed and exported to an FMU (compiled again only
#      when the composed model, library or compiler changed), checked, and
#      written as a linkable shim;
#   4. the vehicle runtime built with those models (build/runtime-release);
#   5. ArduPilot configured with --cpvehicle and built.
#
# Needs only the system prerequisites of SETUP.md (git, Python 3.11+, gcc/g++,
# make, cmake, rustup); everything else is pinned here and set up by step 0.
# Compiles with CC=gcc CXX=g++ unless they are set. The submodule's working
# tree is modified by step 2; the pinned commit is not (.gitmodules: ignore = dirty).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
ap=$root/third_party/ardupilot
if (($#)); then vehicles=("$@"); else vehicles=(quad hex rover plane rover_i2); fi
read -r -a targets <<< "${WAF_TARGETS:-copter rover plane}"
cd "$root"

"$root/setup.sh" msl rumoca compose ardupilot venv | sed -n '/MISSING\|WARNING/p'
# ArduPilot's waf and its Python packages, the composer's tools: the repo's venv.
export PATH="$root/build/venv/bin:$PATH"
# The system's compilers by name, never another clang found earlier on PATH.
export CC=${CC:-gcc} CXX=${CXX:-g++}

echo "== ArduPilot $(git submodule status third_party/ardupilot | awk '{print $1}' | tr -d '+-')"
git submodule update --init third_party/ardupilot
# The nested modules a SITL build uses (not ChibiOS and the other board-only ones).
git -C "$ap" submodule update --init --recursive modules/waf modules/mavlink modules/gtest \
  modules/DroneCAN
# Later extensions change earlier patch context; check the final one first.
if ! git -C "$ap" apply --reverse --check "$here/bmp280.patch" 2>/dev/null; then
  if ! git -C "$ap" apply --reverse --check "$here/gnss.patch" 2>/dev/null; then
    if ! git -C "$ap" apply --reverse --check "$here/hooks.patch" 2>/dev/null; then
      git -C "$ap" apply "$here/hooks.patch"
    fi
    git -C "$ap" apply "$here/gnss.patch"
  fi
  git -C "$ap" apply "$here/bmp280.patch"
fi
for f in SIM_CPVehicle.cpp SIM_CPVehicle.h SIM_BMP280.cpp SIM_BMP280.h; do
  ln -sfn "$here/src/$f" "$ap/libraries/SITL/$f"
done

echo "== vehicles: ${vehicles[*]}"
out=$root/build/vehicle-interface
mkdir -p "$out"
for target in "${vehicles[@]}"; do
  eval "$(python3 "$here/runspec.py" "$target")"
  python3 tools/vehicle_interface/build_vehicle_fmu.py "$CONFIG" "$out/$NAME.fmu" --if-changed \
    ${TABLE:+--table "$TABLE"} > /dev/null
  (cd tools/vehicle_interface && python3 -m cp_vehicle_interface prepare "$out/$NAME.fmu" "$out/$NAME" \
     --shim "$NAME" --require pwm_actuation_v1 --require kinematic_state_v1 --require imu_v1 | sed -n 1p)
done
models=("$out"/*/shim)
echo "== linked: $(for m in "${models[@]}"; do basename "$(dirname "$m")"; done | tr '\n' ' ')"

echo "== runtime"
cmake -S runtime -B build/runtime-release -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DCPV_MODELS="$(IFS=';'; echo "${models[*]}")" > /dev/null
cmake --build build/runtime-release -j > /dev/null

echo "== ArduPilot SITL: ${targets[*]}"
cd "$ap"
./waf configure --board sitl --cpvehicle="$root" > /dev/null
./waf "${targets[@]}"
echo "binaries: $ap/build/sitl/bin; run: $here/run.sh VEHICLE"
