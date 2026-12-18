# Курсовий проєкт: автономний політ БПЛА лабіринтом (варіант 32)

Квадрокоптер у симуляторі сам пролітає лабіринт `maze` через 5 контрольних точок.
Карту він будує під час польоту (2D LiDAR + Cartographer), шлях планує алгоритмом A*,
обминає статичну й динамічну перешкоди і сідає. Усі польоти — лише в симуляції.

Варіант 32: маршрут R04_v32, A* (4 сусіди, манхеттенська евристика, w = 1,0), безпечний відступ
0,6 м, гранична швидкість 0,8 м/с. Досліджуваний параметр — допустима помилка точки
0,10 / 0,20 / 0,40 м (базове значення 0,20 м). Точки P3 і P5 лежали на стінах, тому їх зсунуто
на 0,8 м: `docs/route_changes.md`.

Стек: ROS 2 Humble, Gazebo Harmonic (gz-sim 8), ArduPilot SITL (ArduCopter, інтерфейс DDS
`/ap/v1/*`), Cartographer 2D.

## Вимоги

- Ubuntu 22.04, ROS 2 Humble у `/opt/ros/humble`, пакети `ros-humble-cartographer-ros` і
  `ros-humble-twist-stamper`.
- Gazebo Harmonic і робочий простір ArduPilot з пакетами `ardupilot_gz`, `ardupilot_sitl`,
  `micro_ros_agent`, зібраний у `~/ardu_ws` (інший шлях — змінна `ARDU_WS`), за інструкцією
  ArduPilot «ROS 2 with Gazebo» (джерело [3] нижче).
- Python 3.10: numpy, PyYAML; для тестів — pytest і pytest-cov.
- Для запуску з вікнами — графічний сеанс. На ВМ з 4 vCPU симуляція йде у 0,2–0,35 реального часу
  (`docs/performance.md`).

## Швидкий старт

Усі команди виконуються з кореня репозиторію.

```bash
scripts/build.sh                                   # 1. складання (colcon) → build/, install/
scripts/run_tests.sh                               # 2. тести, симуляція не потрібна
scripts/run_mission.sh --background mode:=hover    # 3. зліт, зависання 10 с, посадка
scripts/check_topics.sh                            # 4. поки працює п. 3: теми, частоти, TF
scripts/stop_sim.sh                                # 5. зупинка
```

`run_mission.sh` сам перезбирає пакети й запускає все: Gazebo, ArduPilot SITL, Cartographer і наші
вузли. Журнал запуску — `log/mission_<час>.log`, результат польоту — `log/runs/<run_id>/summary.json`
(поле `result`: `COMPLETED` — успіх). Каталоги `build/`, `install/`, `log/`, `run/` створюються
локально й у git не потрапляють.

## Складання

```bash
scripts/build.sh            # colcon build трьох пакетів: cw32_core, cw32_interfaces, cw32_mission
source scripts/env.sh       # середовище ROS, ~/ardu_ws і наших пакетів (для ручних команд ros2)
```

## Запуск

Одна команда на сценарій (у фоні; без `--background` — у поточному терміналі, зупинка Ctrl+C):

```bash
scripts/run_mission.sh --background mode:=hover                    # Т1: зліт, зависання, посадка
scripts/run_mission.sh --background                                # Т2: маршрут без перешкоди
scripts/run_mission.sh --background scenario:=T3_static            # Т3: статична перешкода
scripts/run_mission.sh --background scenario:=T4_dynamic           # Т4: динамічна перешкода
scripts/run_mission.sh --background waypoint_tolerance:=0.40 run_id:=tol_040   # Т5
```

Аргументи (`launch/mission.launch.py`): `mode` (`mission` | `hover`), `scenario` (`T2_route` |
`T3_static` | `T4_dynamic`), `waypoint_tolerance` (м, типово 0.20), `run_id` (назва каталогу
результатів), `fast` (типово `true` — без вікон, швидше; `fast:=false` — з вікнами Gazebo і RViz),
`sim` (`sim:=false` — лише наші вузли, якщо симуляція вже працює: `scripts/run_sim_mapping.sh --background`).
Параметри алгоритмів, швидкості й тайм-аутів — `config/mission.yaml`; маршрут — `config/routes/`;
сценарії — `config/scenarios/`.

### Для запису відео

Вікна Gazebo і RViz поруч на екрані 1280×800: дрон, перешкоди, карта, шлях.

```bash
scripts/video_flight1.sh       # політ 1: маршрут без перешкод
scripts/video_flight2.sh       # політ 2: статична і динамічна перешкоди
scripts/stop_sim.sh            # після посадки
```

Один політ із вікнами триває 10–13 хв реального часу (RTF ≈ 0,2): записані польоти — 12,0 і 12,7 хв
від команди, з них 10,2 і 11,1 хв від зльоту до посадки (`docs/results/video/README.md`).
Камера Gazebo стежить за дроном згори з висоти ~6,5 м над ним (`scripts/follow_camera.sh`,
запускається з обох команд; висота — `HEIGHT=7 scripts/follow_camera.sh`).
У RViz жовта лінія — останній план A* (`/planning/path`), зелена — шлях, яким дрон летить
зараз (`/mission/active_path`).

### Перешкода в заданій позиції (демонстрація на захисті)

Під час польоту додає коробку 0,5 × 0,5 × 2,5 м у точці світу (X, Y), м:

```bash
scripts/add_obstacle.sh X Y                 # напр.: scripts/add_obstacle.sh -1.27 7.48
scripts/add_obstacle.sh X Y --check-only    # лише перевірити місце
```

Перед створенням перевіряє місце тією самою функцією, що й `obstacle_spawner` (`check_obstacle`):
не на стіні, не на дроні (`/odometry`), не в ще не досягнутій контрольній точці, і з безпечним відступом
0,6 м лишається обхід — з урахуванням усіх уже створених перешкод. Якщо місце не підходить, друкує
причину («на стіні», «на дроні», «у цільовій точці», «на іншій перешкоді», «немає обходу…») і нічого
не створює. Перевірка в польоті — `docs/results/manual_obstacle/`.

## Зупинка

```bash
scripts/stop_sim.sh
```

Зупиняє лише групу процесів із `run/sim.pid` (сигнали INT → TERM → KILL, до 15 с кожен).
Повідомлення «група ще жива, наступний сигнал…» — нормальне: Gazebo і SITL часто не
завершуються за SIGINT.

## Перевірка

```bash
scripts/check_topics.sh        # Т1: RTF, частоти /scan, /odometry, /imu, /tf, /map, /ap/v1/pose/filtered; TF
```

Працює, лише коли запущено симуляцію. Наприкінці друкує «РЕЗУЛЬТАТ: усе OK» (код виходу 0).
Приклад виводу — `docs/results/T1/check_topics.txt`.

## Тести

```bash
scripts/run_tests.sh           # pytest + покриття, без симуляції
```

Тести (каталог `tests/`) перевіряють логіку з `src/cw32_core`: сітку й відступ, A*, згладжування,
автомат місії, слідування шляхом, показники, перешкоди. Очікуваний результат — `67 passed`,
покриття `cw32_core` 99 % (`docs/results/tests.txt`).

## Результати й документація

- `docs/design.md` — проєкт системи: вузли, теми, автомат станів, параметри.
- `docs/results/` — журнали й підсумки польотів Т1–Т5; `docs/results/audit.md` — перевірка за журналами;
  `docs/results/video/` — журнали польотів, записаних на відео.
- `docs/report_data.md` — усі числа для пояснювальної записки з файлами-джерелами.
- `docs/requirements_check.md` — вимоги розд. 11 методички й NFR-1…NFR-12: що виконано і де доказ.
- `docs/decisions.md` — дрібні рішення під час роботи.

## Структура

| Каталог | Вміст |
|---|---|
| `src/cw32_core` | логіка без ROS: сітка, A*, згладжування, автомат місії, слідування шляхом |
| `src/cw32_mission` | 7 вузлів ROS 2 |
| `src/cw32_interfaces` | сервіс планування `PlanPath.srv` |
| `config/` | параметри, маршрути, сценарії, Cartographer, RViz, Gazebo GUI |
| `launch/` | симуляція з картографуванням, Cartographer, місія |
| `scripts/` | складання, запуск, зупинка, перевірки, тести, графіки |
| `tests/` | модульні тести pytest |
| `docs/` | проєкт, схеми, результати, рисунки |

## Запозичені файли й джерела

| Файл проєкту | Що взято | Звідки, ліцензія |
|---|---|---|
| `config/gazebo/video_gui.config` | основа — типовий `gui.config` Gazebo Harmonic; змінено розмір вікна, камеру, прибрано дві панелі | gz-sim 8, Apache-2.0 |
| `config/cartographer/cartographer_2d.lua` | підключає стандартні `map_builder.lua` і `trajectory_builder.lua`; значення параметрів підібрано в проєкті | cartographer, Apache-2.0 |
| `launch/sim_mapping.launch.py` | включає `iris_maze.launch.py` з `ardupilot_gz_bringup`; копіює світ `maze.sdf` у `run/worlds/` з іншим кроком фізики (копія не в git) | ardupilot_gz, GPL-3.0 |
| `config/rviz/*.rviz` | формат файлу, згенерований RViz 2 | rviz2, BSD |

Джерела:

1. Методичні вказівки до курсового проєкту (Львівська політехніка) — у репозиторії немає, матеріал кафедри.
2. Hart P. E., Nilsson N. J., Raphael B. A Formal Basis for the Heuristic Determination of Minimum Cost Paths, 1968. https://doi.org/10.1109/TSSC.1968.300136
3. ArduPilot: ROS 2 with Gazebo. https://ardupilot.org/dev/docs/ros2-gazebo.html
4. ArduPilot: Cartographer SLAM with ROS 2 in SITL. https://ardupilot.org/dev/docs/ros2-cartographer-slam.html
5. Hess W. et al. Real-Time Loop Closure in 2D LIDAR SLAM, 2016. https://doi.org/10.1109/ICRA.2016.7487258
6. Повний список із 19 перевірених джерел — `docs/report_data.md`, розд. 14.
