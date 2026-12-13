#!/usr/bin/env bash
# Start PX4 SITL in Gazebo with the x500_lidar_3d model, talking to ROS 2 over Zenoh.
#
# PX4 spawns models only from its own Tools/simulation/gz/models folder, so the model
# shipped in this package is symlinked there first. `make px4_sitl gz_<model>` forces
# PX4_SIM_MODEL itself, so the PX4 binary is started directly (same command the make
# target runs) with the x500 airframe (4001) and our model.
#
# Env overrides: PX4_DIR (default ~/PX4-Autopilot), PX4_GZ_WORLD (default walls; also any
# world in ./worlds, e.g. obstacle_course),
# HEADLESS=1 (no Gazebo GUI), PX4_PARAMS (default ../config/px4/uav_nav_params.txt, "" for
# none; several files separated by ':', applied in order), GPS_DENIED=1 (no simulated GPS,
# the model with an optical flow sensor, x500_lidar_3d_flow, and
# ../config/px4/gps_denied_params.txt after PX4_PARAMS: run the stack with
# localization:=true), plus any other PX4_* / PX4_GZ_* variable (PX4_PARAM_<NAME>=<value> sets a parameter
# and wins over the file).
# Needs ROS 2 sourced (vendored Gazebo libraries) and rmw_zenohd running. Arguments go to
# the px4 binary: pass -d (no pxh shell) when stdin is not a terminal, e.g. under nohup,
# or the shell prints its prompt in a loop.
set -euo pipefail

PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# Without GPS (GPS_DENIED=1) the model with a downward optical flow sensor too.
MODEL=x500_lidar_3d
[ "${GPS_DENIED:-0}" = 1 ] && MODEL=x500_lidar_3d_flow
BUILD="$PX4_DIR/build/px4_sitl_default"

if ! command -v gz >/dev/null; then
  echo "gz not found: source your ROS 2 workspace first" >&2
  exit 1
fi
if [ ! -x "$BUILD/bin/px4" ]; then
  echo "PX4 SITL not built: run 'make px4_sitl' in $PX4_DIR" >&2
  exit 1
fi

# The models live in the source tree (the drone, and the worlds' textured_ground); prefer
# them over an installed copy so edits apply.
for model in "$HERE"/models/*/; do
  model=${model%/}
  ln -sfn "$model" "$PX4_DIR/Tools/simulation/gz/models/$(basename "$model")"
done
# Same for the worlds shipped here (PX4_GZ_WORLD=obstacle_course): PX4 looks them up by name.
for world in "$HERE"/worlds/*.sdf; do
  [ -e "$world" ] && ln -sfn "$world" "$PX4_DIR/Tools/simulation/gz/worlds/$(basename "$world")"
done

# The stack's PX4 parameters (the same file a real vehicle loads as /etc/extras.txt), passed
# the SITL way: PX4_PARAM_<NAME> environment variables, which PX4's rcS applies at boot.
PARAMS=${PX4_PARAMS-$HERE/../config/px4/uav_nav_params.txt}
if [ "${GPS_DENIED:-0}" = 1 ]; then
  PARAMS="${PARAMS:+$PARAMS:}$HERE/../config/px4/gps_denied_params.txt"
  export PX4_PARAM_SIM_GZ_EN_GPS="${PX4_PARAM_SIM_GZ_EN_GPS:-0}"
fi
# SITL only: headless there is no ground station to lose (unless set by hand).
export PX4_PARAM_NAV_DLL_ACT="${PX4_PARAM_NAV_DLL_ACT:-0}"
# SITL only: horizontal velocity loop of the simulated x500 (PX4 defaults 1.8 and 0.4). With
# the defaults it lags while tilting into an acceleration and then overshoots the path
# follower's 1.5 m/s cruise speed (1.71 m/s); these bring it to about 1.6. A real airframe
# needs its own tuning (README of uav_controllers); set them to the defaults to compare.
export PX4_PARAM_MPC_XY_VEL_P_ACC="${PX4_PARAM_MPC_XY_VEL_P_ACC:-3.0}"
export PX4_PARAM_MPC_XY_VEL_I_ACC="${PX4_PARAM_MPC_XY_VEL_I_ACC:-0.1}"
# A later file's value wins over an earlier one's; a PX4_PARAM_ variable set by hand over both.
declare -A from_files=()
IFS=: read -ra param_files <<< "$PARAMS"
for f in "${param_files[@]}"; do
  [ -n "$f" ] || continue
  while read -r cmd sub name value _; do
    [ "$cmd" = param ] && [ "$sub" = set-default ] || continue
    var="PX4_PARAM_$name"
    if [ -z "${!var+x}" ] || [ -n "${from_files[$var]:-}" ]; then
      export "$var=$value"
      from_files[$var]=1
    fi
  done < "$f"
done

cd "$BUILD/src/modules/simulation/gz_bridge"
exec env \
  PX4_ROS2_MIDDLEWARE="${PX4_ROS2_MIDDLEWARE:-zenoh}" \
  PX4_SYS_AUTOSTART="${PX4_SYS_AUTOSTART:-4001}" \
  PX4_SIM_MODEL="gz_$MODEL" \
  PX4_GZ_WORLD="${PX4_GZ_WORLD:-walls}" \
  GZ_IP="${GZ_IP:-127.0.0.1}" \
  "$BUILD/bin/px4" "$@"
