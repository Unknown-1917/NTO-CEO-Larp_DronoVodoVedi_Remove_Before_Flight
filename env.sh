#!/usr/bin/env bash
# Окружение проекта. Использование (в КАЖДОМ новом терминале):
#
#     source ~/lep_nto/env.sh
#
# Подключает ROS 2 Jazzy, рабочее пространство Clover2 (~/clover2-dev), собранные сообщения
# lep_msgs из этого репозитория и добавляет репозиторий в PYTHONPATH.

# --- где лежит репозиторий -------------------------------------------------------------
if [ -n "${BASH_SOURCE[0]:-}" ]; then
  export LEP_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
else
  export LEP_REPO="$HOME/lep_nto"
fi

# --- рабочее пространство Clover2 (переопределите CLOVER2_WS, если оно в другом месте) --
export CLOVER2_WS="${CLOVER2_WS:-$HOME/clover2-dev}"

# shellcheck disable=SC1091
[ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash
if [ -f "$CLOVER2_WS/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$CLOVER2_WS/install/setup.bash"
else
  echo "[env] ВНИМАНИЕ: $CLOVER2_WS/install/setup.bash не найден — задайте CLOVER2_WS" >&2
fi
if [ -f "$LEP_REPO/ros_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$LEP_REPO/ros_ws/install/setup.bash"
fi

export PYTHONPATH="$LEP_REPO:${PYTHONPATH:-}"
# модели ЛЭП и текстуры маркеров доступны Gazebo и без запуска launch-файла
export GZ_SIM_RESOURCE_PATH="$LEP_REPO/generated/models:$LEP_REPO/02_lep_models/models:${GZ_SIM_RESOURCE_PATH:-}"

echo "[env] репозиторий: $LEP_REPO | clover2: $CLOVER2_WS"
