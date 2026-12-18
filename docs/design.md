# Проєкт системи автономного керування БПЛА (варіант 32)

Статус: реалізовано (етап 4). Документ описує систему такою, як вона є в коді.
Порівняно з першим проєктом спрощено (обмеження обсягу коду): path_monitor і safety_monitor
об'єднано у вузол `monitor`; сервіси ArduPilot викликає модуль-адаптер `ardupilot.py`
у mission_manager; дію FollowPath замінено темою `/mission/active_path`; власні повідомлення
замінено однією темою подій `/mission/events` (JSON), власний інтерфейс лише `srv/PlanPath`.

## 1. Вихідні дані варіанта 32

| Параметр | Значення | Джерело |
|---|---|---|
| Маршрут | R04 з виправленими P3, P5: `config/routes/R04_v32.yaml` | методичка, табл. 9; `docs/route_changes.md` |
| Алгоритм | **A**: A*, 4 сусіди, манхеттенська евристика, вага h = 1,0 | табл. 10, 11 |
| Безпечний відступ | 0,6 м | табл. 11 |
| Гранична швидкість | 0,8 м/с | табл. 11 |
| Допустима помилка точки | 0,20 м (базова) | розд. 6 |
| Згладжування | до припинення змін (базове) | розд. 6 |
| Досліджуваний параметр | допустима помилка: 0,10 / 0,20 / 0,40 м | табл. 6, 11 |
| Середовище | Gazebo Harmonic, ArduPilot SITL (`~/ardu_ws`), ROS 2 Humble, Cartographer | розд. 1, 4 |

Абсолютні цілі: x = x0 − Δx, y = y0 − Δy, де (x0; y0) — положення дрона в кадрі `map`
на момент старту місії (формули 3–4).

## 2. Загальна ідея простими словами

Система складається з трьох шарів.

1. **Готова інфраструктура.** Gazebo моделює світ і дрон, ArduPilot SITL — польотний контролер,
   Cartographer будує карту з LiDAR. Їх ми лише запускаємо (`launch/sim_mapping.launch.py`).
2. **Наші вузли ROS 2** (пакет `cw32_mission`). Кожен вузол відповідає за одну справу:
   «диригент» місії, планувальник, виконавець шляху, монітор безпеки, адаптер ArduPilot, журнал,
   генератор перешкод для сценаріїв Т3/Т4.
3. **Бібліотека без ROS** (`cw32_core`): сітка карти, розширення перешкод, A*, згладжування,
   перевірка досягнення точки, автомат станів. Вузли ROS — лише тонкі обгортки над нею,
   тому основну логіку можна тестувати pytest без симуляції (NFR-5, NFR-11, NFR-12).

Ключові рішення:
- **ArduPilot знають лише два місця:** модуль `cw32_mission/ardupilot.py` (сервіси режиму,
  arm, зльоту, номери режимів GUIDED = 4, LAND = 9) і вузол `flight_interface` (команди
  швидкості). Зміниться спосіб керування — переписуємо ці два файли.
- **Планувальник замінний.** Вузол `planner` викликає алгоритм через інтерфейс `PathPlanner`,
  а який саме — визначає параметр `planner.algorithm` (розд. 6).
- **Усі тайм-аути — у часі симуляції** (`use_sim_time: true`). RTF у нас ≈ 0,35
  (`docs/performance.md`), і в реальному часі тайм-аути спрацьовували б хибно.
- **Позиція для керування** — з TF `map → base_link` (Cartographer + Gazebo), тобто в тій самій
  системі координат, що й карта. **Висота** — з `/odometry`, відлічена від z на землі (≈ 0,2 м). **Еталонна позиція для показників** — `/odometry` з Gazebo
  (ground truth): так ми чесно міряємо похибку точки й пройдену відстань.
- **Команди швидкості** follower формує в кадрі `map`, а `flight_interface` повертає їх у кадр
  `base_link` за поточним курсом і надсилає в `/ap/v1/cmd_vel`. Тоді нам не потрібно, щоб
  локальна система координат ArduPilot збігалася з картою Cartographer.

## 3. Вузли ROS 2 і відповідальність

| Вузол | Відповідальність | Чого НЕ робить |
|---|---|---|
| `mission_manager` | Автомат станів місії (розд. 7); читає маршрут; (Δx; Δy) → цілі; через `ardupilot.py` — prearm, GUIDED, arm, зліт, LAND; викликає планування; публікує активний шлях; вирішує, що точку досягнуто; реагує на блокування, аварії й тайм-аути; публікує події | не рахує шляхів, не шле швидкостей |
| `planner` | Сервіс `/planning/plan_path`: `/map` → сітка → відступ → алгоритм → згладжування → показники табл. 7 | не знає про місію й ArduPilot |
| `path_follower` | Веде дрон активним шляхом, 20 Гц, швидкість залежить від відстані й ≤ 0,8 м/с; порожній шлях → нульова швидкість. vz = 0: висоту тримає ArduPilot | не перевіряє перешкод, не планує |
| `flight_interface` | Повертає команду з кадру `map` у `base_link` за курсом з TF і шле в `/ap/v1/cmd_vel`; немає команд 0,5 с → один раз нуль; немає TF → нуль | не приймає рішень |
| `monitor` | Свіжість `/scan`, `/odometry`, `/map`, `/ap/v1/status`, TF; мінімальна відстань LiDAR → `/safety/status` (OK / WARN / CRITICAL). Чи перекрито решту активного шляху на новій карті або точками LiDAR у коридорі → `/path_monitor/blocked` | не зупиняє дрон сам — лише повідомляє |
| `mission_logger` | Пише `events.csv`, `trajectory.csv`, `summary.json` у `log/runs/<id>/`; рахує показники розд. 9–10 (`MissionMetrics`) | не впливає на політ |
| `obstacle_spawner` | Сценарій `static`: перешкода з YAML, щойно відомий маршрут (до зльоту). `dynamic`: через `dynamic_delay` с руху — випадкове місце на решті шляху (seed). Перевіряє місце, створює коробку 0,5 × 0,5 × 2,5 м у Gazebo, пише подію | у сценарії `none` нічого не робить |

Уся логіка — у бібліотеці `cw32_core` (без ROS): `geometry`, `route`, `grid`, `planners`,
`smoothing`, `pipeline`, `follower`, `mission_fsm`, `obstacles`, `metrics`. Вузли — обгортки.

## 4. Інтерфейси

### 4.1 Теми

| Тема | Тип | Хто → кому |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | ros_gz_bridge → monitor, mission_logger, Cartographer |
| `/odometry` | `nav_msgs/Odometry` (еталон Gazebo) | ros_gz_bridge → mission_manager (висота, швидкість), monitor, mission_logger |
| `/map` | `nav_msgs/OccupancyGrid` | Cartographer → planner, monitor |
| `/tf` | TF `map→odom→base_link` | Cartographer, Gazebo → усі, кому потрібне положення |
| `/ap/v1/status` | `ardupilot_msgs/Status` | ArduPilot → mission_manager, monitor |
| `/ap/v1/cmd_vel` | `geometry_msgs/TwistStamped` (`base_link`) | flight_interface → ArduPilot |
| `/uav/cmd_vel` | `geometry_msgs/TwistStamped` (`map`) | path_follower → flight_interface |
| `/mission/active_path` | `nav_msgs/Path` (порожній = стоп) | mission_manager → path_follower, monitor, obstacle_spawner |
| `/mission/events` | `std_msgs/String` (JSON) | mission_manager, obstacle_spawner → mission_logger, obstacle_spawner |
| `/safety/status` | `std_msgs/String` | monitor → mission_manager |
| `/path_monitor/blocked` | `std_msgs/String` (причина) | monitor → mission_manager |
| `/planning/path` | `nav_msgs/Path` | planner → RViz |

Типи подій у `/mission/events`: `route` (старт і цілі), `state` (новий стан, попередній, подія,
номер точки), `plan` (успіх, причина, показники табл. 7), `waypoint` (ціль, факт, похибка e),
`blocked` (причина, лічильник перебудов), `service_failed`, `obstacle` (тип, seed, x, y,
спроби, створено чи ні, причина відмови). Поле `t` — час симуляції.

### 4.2 Сервіси

| Ім'я | Тип | Сервер → клієнт |
|---|---|---|
| `/planning/plan_path` | `cw32_interfaces/srv/PlanPath`: start, goal → success, reason, path, plan_time_ms, expanded_cells, planned_length_m, raw_length_m, straight_moves, diagonal_moves, turns | planner → mission_manager |
| `/ap/v1/prearm_check` | `std_srvs/Trigger` | ArduPilot → mission_manager |
| `/ap/v1/mode_switch` | `ardupilot_msgs/srv/ModeSwitch` | ArduPilot → mission_manager |
| `/ap/v1/arm_motors` | `ardupilot_msgs/srv/ArmMotors` | ArduPilot → mission_manager |
| `/ap/v1/experimental/takeoff` | `ardupilot_msgs/srv/Takeoff` | ArduPilot → mission_manager |
| `/world/maze/create` | gz `EntityFactory` | Gazebo → obstacle_spawner (`gz service`) |

Сервіси ArduPilot викликаються асинхронно, не частіше 1 раз/с; відмова → повтор до тайм-ауту стану.

### 4.3 Параметри (`config/mission.yaml`, NFR-2)

| Вузол | Параметр | Значення |
|---|---|---|
| усі (`/**`) | `use_sim_time`, `safety_margin`, `tf_timeout` | true, **0,6 м**, 0,5 с |
| mission_manager | `flight_altitude`, `waypoint_hold_time`, `hover_time` | 1,5 м, 1,0 с, 10 с |
| | тайм-аути готовності / arm / зльоту / ділянки / місії / перепланування | 120 / 30 / 60 / 180 / 900 / 15 с |
| | `max_replans_per_segment`, `hold_min_time`, `stop_speed` | 15, 1,5 с, 0,1 м/с |
| planner | `algorithm`, `neighbors`, `heuristic`, `weight` | `astar`, 4, `manhattan`, 1,0 |
| | `occupied_threshold`, `unknown_cost`, `smoothing`, `map_timeout` | 51, 5,0, `until_converged`, 10 с |
| path_follower | `max_speed`, `min_speed`, `k_p`, `switch_radius`, `corner_speed`, `rate` | **0,8**, 0,1 м/с, 0,8, 0,3 м, 0,4 м/с, 20 Гц |
| flight_interface | `cmd_timeout`, `rate` | 0,5 с, 20 Гц |
| monitor | `critical_distance`, `warn_distance`, `corridor_half_width`, `lidar_lookahead` | 0,30, 0,45, 0,4, 2,0 м |
| | тайм-аути scan / odom / map / status | 1 / 1 / 10 / 2 с |
| obstacle_spawner | `scenario`, `size`, `height`, `static_x/y`, `seed`, `dynamic_delay` | з `config/scenarios/*.yaml` |

Аргументи `launch/mission.launch.py`: `mode` (mission | hover), `scenario` (T2_route | T3_static |
T4_dynamic), `waypoint_tolerance` (**0,20**; експерименти 0,10 / 0,40), `route`, `run_id`, `sim`,
`fast`. Їх немає в секціях вузлів YAML: у Humble секція вузла має пріоритет над параметрами
з launch. `map_timeout` = 10 с, бо Cartographer оновлює `/map` раз на 1 с реального часу
(≈ 3 с симуляції при RTF ≈ 0,35).

## 5. Схема обміну даними

![Схема обміну даними](diagrams/architecture.png)

- **mission_manager** — «диригент»: просить `planner` шлях (сервіс), публікує його в
  `/mission/active_path`, вмикає двигуни й саджає дрон через сервіси ArduPilot.
- **path_follower** перетворює шлях на бажану швидкість у кадрі `map`; **flight_interface**
  повертає її в кадр корпусу й пересилає ArduPilot, а якщо команди зникли — шле нуль.
- **monitor** — «спостерігач»: повідомляє про застарілі дані, близьку перешкоду або перекритий
  шлях; рішення ухвалює mission_manager (зупинка = порожній шлях).
- **mission_logger** записує все для звіту; **obstacle_spawner** створює перешкоди для Т3/Т4.

## 6. Замінний планувальник (NFR-8)

![Будова планувальника](diagrams/planner_plugins.png)

- Інтерфейс `PathPlanner.plan(grid, start, goal) → PlanResult` (`planners.py`).
- Варіант 32 — `AStarPlanner(neighbors=4, heuristic="manhattan", weight=1.0)`; купа з ключем
  (f, −g, номер): при рівних f — глибший вузол. Діагональ крізь кут заборонена (розд. 8.2).
- Реєстр `PLANNERS`: `astar` (параметри з YAML), `weighted_astar` (8 сусідів, діагональна, w = 1,5),
  `dijkstra` (h = 0). Новий алгоритм — новий клас і рядок у реєстрі.
- `plan_path()` (`pipeline.py`): ціль поза картою → карта доповнюється невідомими клітинами;
  перешкоди розширюються на 0,6 м; невідомі клітини дозволені з вартістю 5 (розд. 8.1);
  старт у зоні відступу → найближча вільна клітина в радіусі 1 м; ціль у перешкоді → відмова.
- Метри → клітини за формулами 5–6, назад — центр клітини. Перша вершина шляху — фактичне
  положення, остання — точна ціль.

## 7. Автомат станів місії

![Стани місії](diagrams/mission_states.png)

Таблиця переходів — `cw32_core/mission_fsm.py`; обробник кожного стану — метод `on_<стан>`
у `mission_manager.py`, викликається кожні 0,1 с і повертає подію.

| Стан | Що відбувається | Вихід (подія → стан) |
|---|---|---|
| `CHECK_READINESS` | чекаємо TF, статус ArduPilot, `/safety/status` без CRITICAL, сервіс планування; обчислюємо цілі; `prearm_check` | ready → `ARMING`; timeout → `FAILED_ON_GROUND` |
| `ARMING` | GUIDED, потім arm (повтори) | armed → `TAKEOFF`; failed / timeout → `FAILED_ON_GROUND` |
| `TAKEOFF` | `takeoff(1,5)` | висота над землею ≥ 90 % → `SELECT_WAYPOINT` (або `HOVERING` у режимі hover); timeout → `EMERGENCY_LANDING` |
| `HOVERING` | лише тест: зависання `hover_time` | done → `LANDING` |
| `SELECT_WAYPOINT` | наступна Pi, лічильник перебудов = 0 | next → `PLANNING`; no_more → `LANDING` |
| `PLANNING` | стоп; запит шляху раз на 1 с | path_found → `FOLLOWING`; timeout (15 с) → `EMERGENCY_LANDING` |
| `FOLLOWING` | рух | e ≤ допуску → `WAYPOINT_REACHED`; blocked → `HOLD_BLOCKED`; timeout → `EMERGENCY_LANDING` |
| `WAYPOINT_REACHED` | стоп, подія `waypoint` з похибкою e, утримання 1 с | done → `SELECT_WAYPOINT` |
| `HOLD_BLOCKED` | стоп, лічильник перебудов + 1 | зупинився і ≥ 1,5 с → `PLANNING`; > 15 перебудов → `EMERGENCY_LANDING` |
| `LANDING`, `EMERGENCY_LANDING` | стоп, режим LAND | роззброєно → `COMPLETED` / `ABORTED` |

Глобально: у повітрі `CRITICAL` від monitor або тайм-аут місії → `EMERGENCY_LANDING`;
неочікуване роззброєння → `ABORTED` (у повітрі) або `FAILED_ON_GROUND` (на землі).

## 8. Обробка помилок (розд. 8.5 методички)

| Помилка | Хто виявляє | Реакція |
|---|---|---|
| немає одометрії, карти, LiDAR, TF | monitor (вік даних); PoseSource (вік TF) | до зльоту — очікування до тайм-ауту; у повітрі — CRITICAL → аварійна посадка; без TF follower і flight_interface шлють нуль |
| відмова сервісу режиму, arm, зльоту, посадки | `ardupilot.py` (відповідь false) | подія `service_failed`, повтор раз на 1 с до тайм-ауту стану |
| неочікуване роззброєння | mission_manager (`/ap/v1/status`) | `ABORTED` / `FAILED_ON_GROUND` |
| немає шляху до точки | planner (`success=false`, причина) | повтор до `replan_timeout` → аварійна посадка |
| немає оновлення маршруту після блокування | mission_manager | `replan_timeout`, `max_replans_per_segment` → аварійна посадка |
| тайм-аут зльоту, ділянки, місії | mission_manager | аварійна посадка |
| ближче за критичну відстань | monitor (LiDAR < 0,30 м) | CRITICAL → аварійна посадка |
| вузол завершується | `common.run` | коректне `destroy_node` / `try_shutdown`; журнал дописує `summary.json` |

## 9. Журнал і показники (FR-13, розд. 9–10)

`log/runs/<run_id>/`: `events.csv` (усі події JSON), `trajectory.csv` (еталонна позиція 5 Гц),
`summary.json`:

| Показник | Поле | Як рахується |
|---|---|---|
| значення досліджуваного параметра | `study_parameter`, `study_value` | з launch |
| довжина запланованого шляху | `planned_length_m` | сума перших (початкових) шляхів до кожної точки |
| фактично пройдена відстань | `travelled_m` | сума переміщень за `/odometry` у повітрі |
| час планування | `plan_time_ms_total`, `_max` | від карти й цілі до готового шляху, усі плани |
| розгорнуті клітини | `expanded_cells` (+ `_all_plans`) | початкові плани (+ з перебудовами) |
| кількість перебудов | `replans` | повторні плани до тієї ж точки |
| H/V і діагональні переходи | `straight_moves`, `diagonal_moves` | початковий шлях A* |
| повороти | `turns` | після згладжування |
| тривалість місії | `mission_time_s` | від входу в TAKEOFF до кінцевого стану |
| мінімальна відстань | `min_distance_m` | найменше коректне значення LiDAR у повітрі |
| похибка точок | `waypoint_errors_m`, `max_waypoint_error_m` | формула 8 у момент досягнення |
| успішність, результат | `success`, `result` | COMPLETED = усі точки + штатна посадка |
| перешкоди | `obstacles` | seed, координати, спроби |

## 10. Вимоги та як їх виконано

### 10.1 Функціональні

| Код | Як виконано | Де | Перевірка |
|---|---|---|---|
| FR-1 | `CHECK_READINESS`: TF, статус, монітор, сервіс планування, `prearm_check` | mission_manager | політ hover; тести автомата |
| FR-2 | `ARMING`, `TAKEOFF` | mission_manager, ardupilot.py | політ hover |
| FR-3 | `/odometry`, `/scan`, `/map`, TF | monitor, planner, PoseSource | політ hover; `scripts/check_topics.sh` |
| FR-4 | YAML ≥ 4 точок, перевірка при старті | route.py | тести |
| FR-5, FR-6 | A* 4 сусіди, манхеттенська, w = 1; сервіс планування | planners.py, pipeline.py, planner | тести (звірка з BFS) |
| FR-7 | v = clamp(k_p·d, 0,1, 0,8), гальмування на поворотах | follower.py, path_follower | тести |
| FR-8 | e ≤ `waypoint_tolerance` | geometry.py, mission_manager | тести |
| FR-9 | перекриття шляху на новій карті → `HOLD_BLOCKED` → план від поточного положення | pipeline.py, monitor | тести; Т3, Т4 (`docs/results/T3`, `T4`) |
| FR-10 | точки LiDAR у коридорі 0,4 м попереду → стоп і перебудова | follower.py, monitor | тести; Т4 (`docs/results/T4`) |
| FR-11 | `no_more` → `LANDING` | mission_fsm.py | тести; hover |
| FR-12 | `EMERGENCY_LANDING` / `FAILED_ON_GROUND` (розд. 8) | mission_fsm.py, mission_manager | тести автомата |
| FR-13 | mission_logger | metrics.py | тести; журнал польоту hover |

### 10.2 Нефункціональні

| Код | Як виконано |
|---|---|
| NFR-1 | `scripts/run_mission.sh --background [аргументи]`, зупинка `scripts/stop_sim.sh` |
| NFR-2 | `config/mission.yaml`, `config/scenarios/`, `config/routes/`, аргументи launch |
| NFR-3 | `README.md`, відносні шляхи (від кореня проєкту або через ament_index) |
| NFR-4 | кінцеві стани; порожній шлях = стоп; сторожовий таймер; `common.run` |
| NFR-5, NFR-11 | логіка в `cw32_core` без ROS, pytest без симуляції |
| NFR-6 | лише SITL і Gazebo, `use_sim_time` |
| NFR-7 | 7 вузлів і 10 модулів, кожен з однією відповідальністю |
| NFR-8 | `PathPlanner` + `PLANNERS` + параметр `algorithm` |
| NFR-9 | маршрути й сценарії — YAML; нова реакція — новий стан/перехід у таблиці автомата |
| NFR-10 | спільне — у `common.py` (параметри, TF, Path/Twist, події, запуск) і `cw32_core` |
| NFR-12 | `scripts/run_tests.sh` (pytest + покриття) |

## 11. Структура репозиторію

```
config/mission.yaml            # параметри всіх вузлів
config/scenarios/              # T2_route, T3_static, T4_dynamic
config/routes/                 # R04_original, R04_v32
config/cartographer/, config/rviz/, config/gazebo/   # SLAM, RViz, Gazebo GUI для відео
src/cw32_core/                 # логіка без ROS (ament_python)
src/cw32_interfaces/           # srv/PlanPath (ament_cmake)
src/cw32_mission/              # вузли ROS 2 (ament_python)
launch/sim_mapping.launch.py   # симуляція + Cartographer
launch/mission.launch.py       # симуляція + наші вузли
tests/                         # pytest
scripts/                       # env, build, run_*, stop_sim, run_tests, перевірки й заміри
docs/                          # проєкт, схеми, зміни маршруту, продуктивність, результати
                               # (docs/results/), дані для записки, перевірка вимог
```

## 12. Ризики й відкриті питання

- **Швидкодія:** RTF ≈ 0,35 без вікон (`docs/performance.md`), ≈ 0,2 з вікнами. Оцінку до польотів
  (63 м, ≈ 80 с) замінили виміри: заплановано 48,9–49,1 м, пройдено 53,7–57,0 м, час місії
  105,7–121,6 с модельного (`docs/results/*/summary.json`, `docs/report_data.md` розд. 8–9);
  з вікнами — 8–11 хв реального часу (`docs/results/rehearsal/README.md`).
- **Дрейф SLAM:** якщо `map` розійдеться з еталоном, похибка точки за `/odometry` зросте.
  Перевіряємо в Т2 порівнянням `trajectory.csv`.
- **Невідомі клітини:** на старті більша частина лабіринту невідома. Плануємо через них
  зі штрафом `unknown_cost`, а monitor за LiDAR перевіряє фактичний прохід (розд. 8.1).
- **LiDAR 2D на висоті польоту:** бачить лише стіни на рівні дрона; стіни в maze мають 4 м,
  тож для висоти 1,5 м це прийнятно.
- **Точки P3, P5 змінено** (`docs/route_changes.md`). При рівній довжині A* бік P3 обрано за
  меншою кількістю розгорнутих клітин — це правило треба погодити з керівником.
- **Кадр map = світ Gazebo.** obstacle_spawner перевіряє місце за стінами з `maze.sdf` у
  координатах світу, а положення дрона бере з кадру `map`. Це правильно, бо дрон стартує в
  (0; 0) світу з курсом 0, а Cartographer починає `map` з положення старту.
- **Перевірено в симуляції (2026-12-18):** Т2, Т3, Т4, Т5 — `docs/results/`, перевірка за журналами — `docs/results/audit.md`.
