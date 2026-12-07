#!/usr/bin/env bash

if [ -n "${BASH_SOURCE[0]:-}" ]; then
  export LEP_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
else
  export LEP_REPO="$HOME/lep_nto"
fi

export CLOVER2_WS="${CLOVER2_WS:-$HOME/clover2-dev}"

[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
if [ -f "$CLOVER2_WS/install/setup.bash" ]; then
  source "$CLOVER2_WS/install/setup.bash"
else
  echo "[env] ВНИМАНИЕ: $CLOVER2_WS/install/setup.bash не найден - задайте CLOVER2_WS" >&2
fi
if [ -f "$LEP_REPO/ros_ws/install/setup.bash" ]; then
  source "$LEP_REPO/ros_ws/install/setup.bash"
fi

export PYTHONPATH="$LEP_REPO:${PYTHONPATH:-}"
export GZ_SIM_RESOURCE_PATH="$LEP_REPO/generated/models:$LEP_REPO/02_lep_models/models:${GZ_SIM_RESOURCE_PATH:-}"

echo "[env] репозиторий: $LEP_REPO | clover2: $CLOVER2_WS"
