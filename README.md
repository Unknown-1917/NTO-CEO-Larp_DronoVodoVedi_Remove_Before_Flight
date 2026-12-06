# НТО 26/27. Этап 2. КЗ. Летающая робототехника

Квадрокоптер Clover2 работает в Gazebo Harmonic, находит три опоры, определяет их положение, лицевую
сторону и состояние двенадцати изоляторов, публикует результат в `/insulators`,
возвращается на старт и садится.

Цвета изоляторов означают состояние:

- чёрный - исправен;
- коричневый - износ;
- красный - дефект.

Номера изоляторов на опоре считаются по виду с лицевой стороны (там, где синяя
табличка): 1 - верхний правый, 2 - верхний левый, 3 - нижний левый,
4 - нижний правый.

## Что лежит в репозитории

- `01_simulator_setup/` - карта ArUco, launch-файл, проверка камер;
- `02_lep_models/` - модели опоры, изоляторов и проводов;
- `03_world_generation/` - генератор случайного расположения опор;
- `04_survey_node/` - нода облёта, зрение, сообщения и тесты;
- `05_web_app/` - веб-панель для запуска миссии и просмотра результатов;
- `config/arena.yaml` - размеры арены и параметры карты маркеров;
- `lep_common/` - общие константы и генерация SDF.

Каталог `generated/` создаётся скриптами. В git его хранить не нужно.

## Подготовка
### Ubuntu в VMware

1. Скачай образ симулятора в формате `.ova` с
   [klever-doc.tech](https://klever-doc.tech/).
2. Открой VMware Workstation Pro: **File -> Open** и выбери `.ova`.
3. Перед первым запуском открой **Edit virtual machine settings**:
   - **Processors -> Virtualization Engine** - сними галочку
     `Virtualize Intel VT-x/EPT or AMD-V/RVI`;
   - **Display** - поставь видеопамять 1 ГБ или больше, включи 3D-ускорение.
4. Нажми **Power on this virtual machine**.
5. При первом запуске Ubuntu выбери язык, часовой пояс и создай пользователя.
   Логин и пароль понадобятся для `sudo`.
6. Открой терминал.
Нужна виртуальная машина с Clover2, ROS 2 Jazzy и Gazebo Harmonic. Обычно в ней
уже есть рабочее пространство `~/clover2-dev`. Также нужны `git`, `numpy`,
`opencv-python` с модулем `aruco` и `pyyaml`.

Склонируйте репозиторий и один раз выполните настройку:

```bash
cd ~
git clone https://github.com/Unknown-1917/NTO-CEO-Larp_DronoVodoVedi_Remove_Before_Flight.git lep_nto
cd lep_nto
bash 01_simulator_setup/setup_simulator.sh
```

Скрипт собирает `lep_msgs`, готовит карту ArUco, модели и первый случайный мир.
Если меняли `config/arena.yaml`, запустите его ещё раз.

В каждом новом терминале нужно подключать окружение:

```bash
source ~/lep_nto/env.sh
```
Все команды ниже выполняются **в Ubuntu**, а не в PowerShell. В PowerShell нет
`sudo` и `apt`.

Проверь сеть и установи git:

```bash
sudo apt update
sudo apt install -y git
```
## Запуск

Сгенерировать новый мир:

```bash
python3 03_world_generation/generate_world.py
python3 03_world_generation/generate_world.py --seed 42
```

Запустить симулятор:
```bash
cd ~/lep_nto
source env.sh
ros2 launch ~/lep_nto/01_simulator_setup/launch/lep_sim.launch.py
```
Проверить камеры:
```bash
cd ~/lep_nto
source env.sh
python3 01_simulator_setup/check_cameras.py
```
В выводе должны быть обе камеры, их `camera_info`, TF и найденные ArUco-маркеры.

Проверить, что локализация по маркерам совпадает с Gazebo. Запускать, когда дрон в воздухе
(например, через 10-15 секунд после старта миссии из пункта ниже):
```bash
python3 01_simulator_setup/check_localization.py
```
Скрипт сравнивает TF `map -> base_link` с настоящей позой модели `px4` в Gazebo. `[OK]` значит,
что карта маркеров и текстуры в мире согласованы. `[FAIL]` с большой разницей по yaw или XY
значит, что текстуры маркеров повёрнуты/отзеркалены: подберите `texture_rot90`/`texture_flip_h/v`.

Запустить ноду обследования:
```bash
cd ~/lep_nto
source env.sh
python3 04_survey_node/survey_node.py
```
Она ждёт команду старта. Чтобы начать сразу, добавьте `--autostart`.
Запустить веб-панель:
```bash
cd ~/lep_nto
source env.sh
python3 05_web_app/server.py
```
Панель открывается на `http://localhost:8080`. Без ROS её можно посмотреть так:
```bash
python3 ~/lep_nto/05_web_app/server.py --demo
```

## Ручное управление

```bash
ros2 service call /lep/start std_srvs/srv/Trigger
ros2 service call /lep/stop std_srvs/srv/Trigger
ros2 service call /lep/kill std_srvs/srv/Trigger
```

Статус миссии и результат:

```bash
ros2 topic echo /lep/status --once
ros2 topic echo /insulators
```

## Проверки без ROS

```bash
python3 04_survey_node/tests/test_perception.py --seeds 20
python3 04_survey_node/tests/test_mission_sim.py --seeds 5
```

Первый тест проверяет зрение на синтетических кадрах, второй - всю логику миссии
с подставным дроном.

## Если что-то не работает

- Нет маркеров или дрон плохо локализуется: запустите `check_localization.py`. Маркеры в мире - тонкие
  `box`, как у штатного `aruco_plane`; по умолчанию `texture_rot90: 3` (картинка повёрнута на 90 градусов
  по часовой стрелке, чтобы маркер лежал прямо при `yaw = 0` в карте). Если проверка не проходит,
  переберите `texture_rot90` (0..3) и `texture_flip_h/v` в `config/arena.yaml`, затем снова запустите
  `setup_simulator.sh` и перезапустите симулятор.
- Нет топиков передней камеры: запускайте именно `lep_sim.launch.py`.
- Не находится `lep_msgs`: пересоберите проект через `setup_simulator.sh` и
  откройте новый терминал.
- Симулятор тормозит: запустите с `gui:=false` и закройте лишние окна.
