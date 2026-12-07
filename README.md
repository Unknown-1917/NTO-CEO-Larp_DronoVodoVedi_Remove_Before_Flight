# Обследование ЛЭП в Gazebo

Квадрокоптер Clover2 в Gazebo Harmonic облетает три опоры ЛЭП, определяет их
координаты, лицевую сторону и состояние 12 изоляторов, публикует результат в
`/insulators`, возвращается на старт и садится.

Чёрный изолятор - исправен, коричневый - износ, красный - дефект.
Нумерация по виду с лицевой стороны (синяя табличка): 1 - верхний правый,
2 - верхний левый, 3 - нижний левый, 4 - нижний правый.

Репозиторий: https://github.com/Unknown-1917/NTO-CEO-Larp_DronoVodoVedi_Remove_Before_Flight

## Подготовка

Нужна виртуальная машина с Clover2, ROS 2 Jazzy и Gazebo Harmonic.

```bash
cd ~
git clone https://github.com/Unknown-1917/NTO-CEO-Larp_DronoVodoVedi_Remove_Before_Flight.git lep_nto
cd lep_nto
bash 01_simulator_setup/setup_simulator.sh
```

Скрипт собирает `lep_msgs`, создаёт карту ArUco, модели и первый мир.

В каждом новом терминале подключайте окружение:

```bash
cd ~/lep_nto
source env.sh
```

## Запуск

Симулятор:

```bash
ros2 launch ~/lep_nto/01_simulator_setup/launch/lep_sim.launch.py
```

Дождитесь в логе `Ready for takeoff!`.

Нода обследования (новый терминал):

```bash
python3 04_survey_node/survey_node.py --autostart
```

Веб-панель (новый терминал):

```bash
python3 05_web_app/server.py
```

Откройте `http://localhost:8080` и нажмите «Старт», если нода запущена без
`--autostart`.

Результат миссии:

```bash
ros2 topic echo /insulators
```

## Новый мир

```bash
python3 03_world_generation/generate_world.py
```

## Проверки без ROS

```bash
python3 04_survey_node/tests/test_perception.py --seeds 20
python3 04_survey_node/tests/test_mission_sim.py --seeds 5
```
