#!/usr/bin/env bash
# Подготовка симулятора к задаче «Обследование ЛЭП». Запускается ОДИН раз в виртуальной машине
# (и повторно после изменения config/arena.yaml).
#
#     bash 01_simulator_setup/setup_simulator.sh [--seed N]
#
# Что делает:
#   1. проверяет окружение (ROS 2 Jazzy, ~/clover2-dev, Python-модули);
#   2. собирает сообщения lep_msgs (локально в ros_ws/ внутри репозитория);
#   3. генерирует РАСШИРЕННУЮ карту ArUco: текстуры + файл карты aruco_map.yaml для локализации
#      + маркеры мира Gazebo — из одного конфига config/arena.yaml, поэтому id, размеры и
#      координаты в карте и в мире совпадают;
#   4. генерирует модели ЛЭП (опора, изоляторы, пролёт);
#   5. генерирует первый случайный мир;
#   6. проверяет, что xacro дрона с включённой ПЕРЕДНЕЙ камерой собирается (вторая камера, отдельные
#      топики image/camera_info и TF-кадры front_camera_link — штатные средства Clover2).
set -eo pipefail   # без -u: setup.bash ROS использует неинициализированные переменные

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SEED_ARG=()
if [ "${1:-}" = "--seed" ] && [ -n "${2:-}" ]; then SEED_ARG=(--seed "$2"); fi

# shellcheck disable=SC1091
source "$REPO/env.sh"

ok()   { echo -e "  \e[32m✔\e[0m $*"; }
fail() { echo -e "  \e[31m✘\e[0m $*"; exit 1; }
step() { echo -e "\n\e[1m== $* ==\e[0m"; }

step "1/6 Проверка окружения"
command -v ros2 >/dev/null || fail "ros2 не найден: установите ROS 2 Jazzy / проверьте образ ВМ"
ok "ros2: $(ros2 --version 2>/dev/null | head -1 || echo jazzy)"
[ -d "$CLOVER2_WS/install" ] || fail "нет $CLOVER2_WS/install — соберите clover2-dev (colcon build) или задайте CLOVER2_WS"
ok "clover2: $CLOVER2_WS"
ros2 pkg prefix clover2_sim >/dev/null 2>&1 || fail "пакет clover2_sim не найден (source $CLOVER2_WS/install/setup.bash)"
ros2 pkg prefix clover2_gz_sim >/dev/null 2>&1 || fail "пакет clover2_gz_sim не найден"
ok "пакеты clover2_sim / clover2_gz_sim найдены"
python3 - <<'PY' || fail "не хватает Python-модулей (cv2 с aruco, numpy, yaml)"
import cv2, numpy, yaml
assert hasattr(cv2, "aruco")
print("  cv2", cv2.__version__)
PY
ok "Python-модули"

step "2/6 Сборка сообщений lep_msgs"
mkdir -p "$REPO/ros_ws"
(
  cd "$REPO/ros_ws"
  colcon build --base-paths "$REPO/04_survey_node/lep_msgs" \
      --build-base "$REPO/ros_ws/build" --install-base "$REPO/ros_ws/install" \
      --symlink-install --event-handlers console_direct+ 2>&1 | tail -n 15
)
# shellcheck disable=SC1091
source "$REPO/ros_ws/install/setup.bash"
ros2 interface show lep_msgs/msg/InsulatorArray >/dev/null || fail "lep_msgs не собрался"
ok "lep_msgs/InsulatorArray доступно"

step "3/6 Карта ArUco (мир + карта локализации из одного конфига)"
python3 "$REPO/01_simulator_setup/generate_aruco_map.py"

step "4/6 Модели ЛЭП"
python3 "$REPO/02_lep_models/make_models.py"

step "5/6 Первый случайный мир"
python3 "$REPO/03_world_generation/generate_world.py" "${SEED_ARG[@]}"

step "6/6 Проверка конфигурации дрона с передней камерой"
DESC="$(ros2 pkg prefix clover2_description)/share/clover2_description"
TMP_SDF="$(mktemp /tmp/lep_klever5_XXXX.sdf)"
if command -v xacro >/dev/null; then
  xacro "$DESC/gazebo/klever5/klever5.sdf.xacro" description_share:="$DESC" \
        enable_main_camera:=true enable_front_camera:=true enable_led_strip:=false \
        rangefinder_type:=raycast > "$TMP_SDF" 2>/dev/null || fail "xacro не собрался"
  grep -q "front_camera" "$TMP_SDF" && ok "в SDF дрона есть front_camera" || fail "front_camera нет в SDF"
  grep -q "main_camera" "$TMP_SDF" && ok "в SDF дрона есть main_camera (нижняя)" || fail "main_camera нет в SDF"
else
  echo "  (xacro не найден — пропускаю проверку)"
fi
rm -f "$TMP_SDF"

cat <<EOF

Готово. Дальше (в отдельных терминалах, в каждом сначала: source $REPO/env.sh):

  1) симулятор:    ros2 launch $REPO/01_simulator_setup/launch/lep_sim.launch.py
  2) проверка:     python3 $REPO/01_simulator_setup/check_cameras.py
  3) обследование: python3 $REPO/04_survey_node/survey_node.py
  4) веб:          python3 $REPO/05_web_app/server.py    (http://localhost:8080)

Новый случайный мир:  python3 $REPO/03_world_generation/generate_world.py   и перезапуск симулятора.
EOF
