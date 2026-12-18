# Курсовий проєкт: автономний політ БПЛА лабіринтом (варіант 32)

ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL (`~/ardu_ws`) + Cartographer.
Маршрут R04_v32, A* (4 сусіди, манхеттенська евристика, w = 1,0), відступ 0,6 м, 0,8 м/с,
досліджуваний параметр — допустима помилка точки 0,10 / 0,20 / 0,40 м.
Проєкт системи: `docs/design.md`; зміни маршруту: `docs/route_changes.md`.

## Вимоги

- Ubuntu 22.04, ROS 2 Humble (`/opt/ros/humble`), `ros-humble-cartographer-ros`, `ros-humble-twist-stamper`;
- робочий простір ArduPilot з `ardupilot_gz`, `ardupilot_sitl`, `micro_ros_agent` у `~/ardu_ws`
  (інший шлях — змінна `ARDU_WS`);
- Python: numpy, PyYAML; для тестів pytest і pytest-cov.

## Складання

```bash
scripts/build.sh            # colcon build → build/, install/ (у git не потрапляють)
source scripts/env.sh       # середовище ROS, ~/ardu_ws і наших пакетів
```

## Запуск і зупинка

```bash
scripts/run_mission.sh --background mode:=hover                    # зліт, зависання, посадка
scripts/run_mission.sh --background                                # Т2: маршрут без перешкоди
scripts/run_mission.sh --background scenario:=T3_static            # Т3: статична перешкода
scripts/run_mission.sh --background scenario:=T4_dynamic           # Т4: динамічна перешкода
scripts/run_mission.sh --background waypoint_tolerance:=0.40 run_id:=tol_040   # Т5
scripts/stop_sim.sh                                                # зупинка всього
```

Для запису відео (вікна Gazebo і RViz поруч на екрані 1280×800: дрон, перешкоди, карта, шлях):

```bash
scripts/video_flight1.sh       # політ 1: маршрут без перешкод
scripts/video_flight2.sh       # політ 2: статична і динамічна перешкоди
scripts/stop_sim.sh            # після посадки
```

Один політ із вікнами триває близько 10 хв реального часу (RTF ≈ 0,2).
Камера Gazebo стежить за дроном згори з висоти ~6,5 м над ним (`scripts/follow_camera.sh`,
запускається з обох команд; висота — `HEIGHT=7 scripts/follow_camera.sh`).

Аргументи: `fast:=false` — з вікнами Gazebo і RViz; `sim:=false` — лише наші вузли
(симуляція вже працює: `scripts/run_sim_mapping.sh --background`).
Журнал запуску — `log/mission_<час>.log`, результати — `log/runs/<run_id>/summary.json`.

## Перевірка

```bash
scripts/run_tests.sh           # модульні тести логіки з покриттям (без симуляції)
scripts/check_topics.sh        # Т1: теми, частоти, TF (симуляція має працювати)
```

## Структура

`src/cw32_core` — логіка без ROS; `src/cw32_mission` — вузли; `src/cw32_interfaces` — сервіс
планування; `config/` — параметри, маршрути, сценарії; `launch/`; `scripts/`; `tests/`; `docs/`.

## Джерела

- Методичні вказівки до курсового проєкту (Львівська політехніка).
- ArduPilot DDS / ardupilot_gz — інтерфейси `/ap/v1/*`, світ `maze`.
- Алгоритм A*: Hart, Nilsson, Raphael (1968). Код написано самостійно, без запозичень.
