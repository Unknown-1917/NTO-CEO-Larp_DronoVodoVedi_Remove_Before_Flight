# НТО 26/27. Этап 2. КЗ. Летающая робототехника

## Подготовка

```bash
cd ~
git clone https://github.com/Unknown-1917/NTO-CEO-Larp_DronoVodoVedi_Remove_Before_Flight.git lep_nto
cd lep_nto
bash 01_simulator_setup/setup_simulator.sh
```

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
## Ссылка на видео
https://drive.google.com/file/d/1jE2PvnstS7yptMg4VlhtdOsQkGNCrTl2/view?usp=sharing
