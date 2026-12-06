#!/usr/bin/env bash
# Заставляет камеру GUI Gazebo следовать за моделью дрона, чтобы он всегда был в кадре
# (требование к видео-записи). Повторяет попытки, пока GUI не поднимется.
#
#   bash follow_drone.sh [имя_модели=px4]
#
# Смещение камеры относительно дрона: сзади-сверху (x=-2.2, y=0, z=1.6 м) в системе дрона.
MODEL="${1:-px4}"
OFFSET="${FOLLOW_OFFSET:-x: -2.2, y: 0.0, z: 1.6}"

for i in $(seq 1 60); do
  if gz service -s /gui/follow \
        --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 \
        --req "data: \"${MODEL}\"" 2>/dev/null | grep -q "true"; then
    gz service -s /gui/follow/offset \
        --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 2000 \
        --req "${OFFSET}" >/dev/null 2>&1
    echo "[follow_drone] камера GUI следует за '${MODEL}'"
    exit 0
  fi
  sleep 2
done
echo "[follow_drone] не удалось включить слежение (GUI не запущен?). Выберите дрон в GUI: правый клик -> Follow."
exit 0
