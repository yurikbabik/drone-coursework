# Проєкт системи автономного керування БПЛА (варіант 32)

Статус: проєкт (етап 3 методички). Коду вузлів ще немає. Імена тем, сервісів і параметрів
нижче — домовленість, яку реалізуємо.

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
   «диригент» місії, планувальник, виконавець шляху, монітори безпеки, адаптер ArduPilot, журнал.
3. **Бібліотека без ROS** (`cw32_core`): сітка карти, розширення перешкод, A*, згладжування,
   перевірка досягнення точки, автомат станів. Вузли ROS — лише тонкі обгортки над нею,
   тому основну логіку можна тестувати pytest без симуляції (NFR-5, NFR-11, NFR-12).

Ключові рішення:
- **Лише `flight_interface` знає про ArduPilot.** Усі інші вузли працюють з нашими темами
  `/uav/*`. Зміниться спосіб керування (MAVROS замість DDS) — переписуємо один вузол.
- **Планувальник замінний.** Вузол `planner` викликає алгоритм через інтерфейс `PathPlanner`,
  а який саме — визначає параметр `planner.algorithm` (розд. 6).
- **Усі тайм-аути — у часі симуляції** (`use_sim_time: true`). RTF у нас ≈ 0,35
  (`docs/performance.md`), і в реальному часі тайм-аути спрацьовували б хибно.
- **Позиція для керування** — з TF `map → base_link` (Cartographer + Gazebo), тобто в тій самій
  системі координат, що й карта. **Еталонна позиція для показників** — `/odometry` з Gazebo
  (ground truth): так ми чесно міряємо похибку точки й пройдену відстань.
- **Команди швидкості** follower формує в кадрі `map`, а `flight_interface` повертає їх у кадр
  `base_link` за поточним курсом і надсилає в `/ap/v1/cmd_vel`. Тоді нам не потрібно, щоб
  локальна система координат ArduPilot збігалася з картою Cartographer.

## 3. Вузли ROS 2 і відповідальність

| Вузол | Відповідальність | Чого НЕ робить |
|---|---|---|
| `mission_manager` | Автомат станів місії (розд. 7); читає маршрут; перетворює (Δx; Δy) у цілі; викликає планування й виконання; вирішує, що точку досягнуто (допуск); реагує на блокування й аварії; публікує стан і події | не рахує шляхів, не шле швидкості |
| `planner` | `/map` → сітка → розширення на відступ → алгоритм → згладжування → перевірка шляху; статистика (час, розгорнуті клітини, переходи, повороти) | не знає про місію й ArduPilot |
| `path_follower` | Сервер дії `/follow_path`: веде дрон шляхом, швидкість залежить від відстані до цілі й обмежена 0,8 м/с, тримає висоту; після досягнення або скасування — нульова швидкість | не перевіряє перешкоди, не планує |
| `path_monitor` | Чи заблоковано активний шлях: після кожного оновлення `/map` перевіряє клітини шляху на розширеній карті; за `/scan` шукає перешкоди в коридорі попереду | не зупиняє дрон сам — лише повідомляє |
| `safety_monitor` | Свіжість `/scan`, `/odometry`, `/map`, TF і `/uav/status`; мінімальна відстань LiDAR (рівні STOP і CRITICAL); неочікуване роззброєння; публікує рівень безпеки | не змінює режимів ArduPilot |
| `flight_interface` | Єдиний адаптер ArduPilot DDS: сервіси режиму, arm, зльоту, посадки; пересилання швидкостей 20 Гц зі сторожовим таймером (немає свіжої команди → нуль); `/uav/status` | не приймає рішень про місію |
| `mission_logger` | Записує стани, події, команди, шлях, еталонну позицію; рахує показники табл. 7 → `log/runs/<id>/` (CSV + JSON) | не впливає на політ |
| `obstacle_spawner` (тести) | За сценарієм створює перешкоду в Gazebo (Т3 — до зльоту, Т4 — під час польоту) | у штатний запуск не входить |

## 4. Інтерфейси

### 4.1 Теми

| Тема | Тип | Хто публікує → хто читає | Частота / QoS |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | ros_gz_bridge → safety_monitor, path_monitor, Cartographer | 10 Гц сим., best effort |
| `/odometry` | `nav_msgs/Odometry` | ros_gz_bridge → safety_monitor, mission_logger | ~50 Гц сим. |
| `/map` | `nav_msgs/OccupancyGrid` | Cartographer → planner, path_monitor | 1 Гц, reliable |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Cartographer (`map→odom`), Gazebo (`odom→base_link`), RSP | — |
| `/ap/v1/status` | `ardupilot_msgs/Status` | ArduPilot → flight_interface | при зміні |
| `/ap/v1/pose/filtered` | `geometry_msgs/PoseStamped` | ArduPilot → flight_interface | ~30 Гц сим. |
| `/ap/v1/cmd_vel` | `geometry_msgs/TwistStamped` (`base_link`) | flight_interface → ArduPilot | 20 Гц |
| `/uav/status` | `cw32_interfaces/UavStatus` | flight_interface → mission_manager, safety_monitor, logger | 5 Гц + при зміні |
| `/uav/cmd_vel` | `geometry_msgs/TwistStamped` (`map`) | path_follower → flight_interface | 20 Гц |
| `/mission/state` | `cw32_interfaces/MissionState` | mission_manager → logger, RViz | при зміні + 1 Гц, transient local |
| `/mission/event` | `cw32_interfaces/MissionEvent` | mission_manager, safety_monitor → logger | подія |
| `/mission/active_path` | `nav_msgs/Path` | path_follower → path_monitor, RViz | при зміні, transient local |
| `/mission/waypoints` | `geometry_msgs/PoseArray` | mission_manager → RViz, logger | transient local |
| `/planning/path` | `nav_msgs/Path` | planner → RViz, logger | після планування |
| `/planning/stats` | `cw32_interfaces/PlannerStats` | planner → logger | після планування |
| `/planning/inflated_map` | `nav_msgs/OccupancyGrid` | planner → RViz | після планування |
| `/path_monitor/blocked` | `cw32_interfaces/PathBlocked` | path_monitor → mission_manager | подія + 2 Гц, поки заблоковано |
| `/safety/status` | `cw32_interfaces/SafetyStatus` | safety_monitor → mission_manager, path_follower | 10 Гц |

### 4.2 Сервіси й дії

| Ім'я | Тип | Сервер → клієнт | Призначення |
|---|---|---|---|
| `/planning/plan_path` | `cw32_interfaces/srv/PlanPath` | planner → mission_manager | старт, ціль → шлях, `success`, причина, статистика |
| `/follow_path` (дія) | `cw32_interfaces/action/FollowPath` | path_follower → mission_manager | ціль: шлях, допуск; зворотний зв'язок: відстань до цілі; результат: досягнуто / скасовано / помилка |
| `/uav/set_mode` | `cw32_interfaces/srv/SetMode` | flight_interface → mission_manager | `GUIDED`, `LAND` (назва → номер режиму ArduCopter) |
| `/uav/arm` | `std_srvs/SetBool` | flight_interface → mission_manager | arm / disarm |
| `/uav/takeoff` | `cw32_interfaces/srv/Takeoff` | flight_interface → mission_manager | висота, м |
| `/uav/land` | `std_srvs/Trigger` | flight_interface → mission_manager | режим LAND |
| `/uav/prearm_check` | `std_srvs/Trigger` | flight_interface → mission_manager | обгортка `/ap/v1/prearm_check` |
| `/ap/v1/mode_switch`, `/ap/v1/arm_motors`, `/ap/v1/experimental/takeoff`, `/ap/v1/prearm_check` | `ardupilot_msgs/srv/*`, `std_srvs/Trigger` | ArduPilot → flight_interface | реальні сервіси ArduPilot DDS |
| `/world/maze/create`, `/world/maze/remove` | gz-сервіси | Gazebo → obstacle_spawner | перешкоди для Т3/Т4 |

### 4.3 Власні повідомлення (пакет `cw32_interfaces`)

- `MissionState`: `state` (рядок), `waypoint_index`, `waypoint_count`, `goal` (Point), `replan_count`, `reason`.
- `MissionEvent`: `stamp`, `type` (`WAYPOINT_REACHED`, `REPLAN`, `ABORT`, …), `waypoint_index`, `value`, `text`.
- `PlannerStats`: `algorithm`, `success`, `plan_time_ms`, `expanded_cells`, `raw_length_m`,
  `smoothed_length_m`, `straight_moves`, `diagonal_moves`, `turns`, `reason`.
- `PathBlocked`: `blocked`, `source` (`MAP`/`LIDAR`), `first_blocked_index`, `distance_ahead_m`.
- `SafetyStatus`: `level` (`OK`/`WARN`/`STOP`/`CRITICAL`), `reasons[]`, `min_range_m`, вік даних (с).
- `UavStatus`: `armed`, `mode`, `guided`, `flying`, `altitude_m`, `failsafe[]`, `connected`.
- `srv/PlanPath`, `srv/SetMode`, `srv/Takeoff`, `action/FollowPath` — як у 4.2.

### 4.4 Параметри (YAML у `config/`, без змін коду — NFR-2)

| Вузол | Параметр | Базове значення | Примітка |
|---|---|---|---|
| mission_manager | `route_file` | `config/routes/R04_v32.yaml` | шлях відносно проєкту |
| | `flight_altitude` | 1,5 м | LiDAR 2D на дроні, стіни 4 м |
| | `waypoint_tolerance` | **0,20 м** | досліджуваний параметр: 0,10 / 0,20 / 0,40 |
| | `waypoint_hold_time` | 1,0 с | утримання після досягнення |
| | `readiness_timeout`, `arm_timeout`, `takeoff_timeout` | 120 / 30 / 60 с | час симуляції |
| | `segment_timeout`, `mission_timeout`, `replan_timeout` | 180 / 900 / 15 с | |
| | `max_replans_per_segment` | 5 | далі — аварійне завершення |
| planner | `algorithm` | `astar` | реєстр: `astar`, `weighted_astar`, `dijkstra` |
| | `neighbors`, `heuristic`, `heuristic_weight` | 4, `manhattan`, 1,0 | варіант A |
| | `safety_margin` | **0,6 м** | розширення перешкод |
| | `occupied_threshold`, `unknown_cost` | 65, 5,0 | невідомі клітини дозволені з більшою вартістю (розд. 8.1) |
| | `smoothing` | `until_converged` | `none` / `one_pass` / `until_converged` |
| path_follower | `max_speed` | **0,8 м/с** | програмне обмеження |
| | `min_speed`, `slowdown_radius`, `k_p`, `lookahead` | 0,1 м/с, 1,0 м, 1,0, 0,4 м | |
| | `altitude_kp`, `rate_hz` | 0,8, 20 Гц | |
| path_monitor | `corridor_half_width`, `lidar_lookahead` | 0,6 м, 2,0 м | |
| safety_monitor | `stop_distance`, `critical_distance` | 0,45 м, 0,30 м | за LiDAR |
| | `scan_timeout`, `odom_timeout`, `tf_timeout`, `map_timeout`, `status_timeout` | 1,0 / 1,0 / 0,5 / 5,0 / 2,0 с | |
| flight_interface | `ap_namespace`, `cmd_rate_hz`, `cmd_timeout` | `/ap/v1`, 20 Гц, 0,5 с | сторожовий таймер |
| mission_logger | `output_dir`, `run_id`, `study_parameter` | `log/runs`, авто, `waypoint_tolerance` | |

Параметри експерименту (наприклад, допуск 0,10 / 0,40) задаються окремими YAML у
`config/experiments/`, які накладаються поверх базового. Маршрут і решта параметрів при цьому
не змінюються (розд. 6 методички).

## 5. Схема обміну даними

![Схема обміну даними](diagrams/architecture.png)

Джерело: `docs/diagrams/architecture.dot`. Простими словами:

- **Gazebo ↔ ArduPilot** обмінюються даними на кожному кроці фізики (lockstep). Сенсори LiDAR та
  одометрія через `ros_gz_bridge` потрапляють у ROS, Cartographer будує з них `/map` і TF.
- **mission_manager** — «диригент». Він просить `planner` побудувати шлях (сервіс), передає шлях
  `path_follower` (дія, яку можна скасувати) і вмикає/вимикає двигуни через `flight_interface`.
- **path_follower** шле лише бажану швидкість у `/uav/cmd_vel`. `flight_interface` пересилає її в
  ArduPilot і, якщо команди перестали надходити, сам шле нуль.
- **path_monitor** і **safety_monitor** — «спостерігачі»: повідомляють про заблокований шлях,
  застарілі дані чи близьку перешкоду, а рішення ухвалює mission_manager.
  Лише сигнал `STOP` path_follower виконує одразу, не чекаючи mission_manager.
- **mission_logger** усе записує для звіту.

## 6. Замінний планувальник (NFR-8)

![Будова планувальника](diagrams/planner_plugins.png)

- Інтерфейс `PathPlanner.plan(grid, start, goal) → PlanResult` (клітини шляху, кількість
  розгорнутих клітин, час, успіх, причина). Вузол `planner` і `mission_manager` знають лише його.
- Реалізація для варіанта 32 — `AStarPlanner(neighbors=4, heuristic="manhattan", weight=1.0)`.
  Варіанти B, C, D методички — це той самий клас з іншими параметрами (8 сусідів, діагональна
  евристика, w = 1,5 або h = 0). Діагональні переходи крізь кут перешкоди заборонені (розд. 8.2).
- Реєстр `PLANNERS = {"astar": …, "weighted_astar": …, "dijkstra": …}`. **Новий алгоритм** —
  це новий клас і один рядок у реєстрі; mission_manager, path_follower і решта не змінюються.
- Конвеєр `PlanningPipeline` (без ROS): `OccupancyGrid` → сітка → розширення на `safety_margin`
  (зайняте + усе ближче 0,6 м) → `plan()` → `PathSmoother` → перевірка шляху на перетини →
  `PathStats`. Згладжування теж замінне: `none` / `one_pass` / `until_converged`.
- Метри → клітини за формулами 5–6: `col = floor((x − origin_x) / resolution)`,
  `row = floor((y − origin_y) / resolution)`. Назад — центр клітини.
- Еталон для перевірки: офлайн-реалізація A* у `scripts/adjust_route.py` вже звірена з BFS
  на 20 сегментах. Довжини R04_v32 (A*, сирі): P1→P5 = 38,40 м (`docs/route_changes.md`).

## 7. Автомат станів місії

![Стани місії](diagrams/mission_states.png)

Джерело: `docs/diagrams/mission_states.dot`.

| Стан | Що відбувається | Вихід (умова → стан) |
|---|---|---|
| `CHECK_READINESS` | чекаємо `/scan`, `/odometry`, `/map`, TF `map→base_link`, `/uav/status`, сервіси; `prearm_check` | усе є → `ARMING`; `readiness_timeout` → `FAILED_ON_GROUND` |
| `ARMING` | `set_mode GUIDED`, `arm` (з повторами) | armed у GUIDED → `TAKEOFF`; відмова/тайм-аут → `FAILED_ON_GROUND` |
| `TAKEOFF` | `takeoff(flight_altitude)`; запам'ятовуємо (x0; y0) | висота ≥ 95 % → `SELECT_WAYPOINT`; тайм-аут → `EMERGENCY_LANDING` |
| `SELECT_WAYPOINT` | беремо наступну Pi | є → `PLANNING`; немає → `LANDING` |
| `PLANNING` | `plan_path` від поточної позиції до Pi | шлях є → `FOLLOWING`; немає → повтор до `replan_timeout` → `EMERGENCY_LANDING` |
| `FOLLOWING` | дія `/follow_path` | e ≤ допуску → `WAYPOINT_REACHED`; блокування або STOP → `HOLD_BLOCKED`; `segment_timeout` → `EMERGENCY_LANDING` |
| `WAYPOINT_REACHED` | нульова швидкість, запис похибки e (формула 8), утримання 1 с | → `SELECT_WAYPOINT` |
| `HOLD_BLOCKED` | скасування дії, нульова швидкість, лічильник перебудов | швидкість ≈ 0 → `PLANNING`; ліміт перебудов → `EMERGENCY_LANDING` |
| `LANDING` | `land` | роззброєно → `COMPLETED` |
| `EMERGENCY_LANDING` | скасування дії, нуль, `land` на місці | приземлився / роззброєно → `ABORTED` |
| `COMPLETED`, `ABORTED`, `FAILED_ON_GROUND` | кінцеві: підсумок у журнал, вузли перестають слати команди (NFR-4) | — |

Глобальні переходи з будь-якого «повітряного» стану в `EMERGENCY_LANDING`: `SafetyStatus=CRITICAL`
(застарілі критичні дані, LiDAR < critical_distance), `mission_timeout`, відмова сервісу
ArduPilot. Неочікуване роззброєння в повітрі → одразу `ABORTED` (керувати вже нічим).

## 8. Обробка помилок (розд. 8.5 методички)

| Помилка | Хто виявляє | Реакція |
|---|---|---|
| немає одометрії, карти, LiDAR або TF | safety_monitor (вік даних) | до зльоту — чекаємо до тайм-ауту; у повітрі — `CRITICAL` → аварійна посадка |
| відмова сервісу режиму, arm, зльоту, посадки | flight_interface (відповідь/тайм-аут) | до зльоту → `FAILED_ON_GROUND`; у повітрі → повтор, далі аварійна посадка |
| неочікуване роззброєння | flight_interface → safety_monitor | `ABORTED`, команди припиняються |
| немає шляху до точки | planner (`success=false`) | повтор до `replan_timeout` → аварійна посадка |
| маршрут не оновлюється після блокування | mission_manager (`max_replans`, `replan_timeout`) | аварійна посадка |
| тайм-аут зльоту, ділянки, місії | mission_manager | аварійна посадка |
| перешкода ближче критичної відстані | safety_monitor (`/scan`) | `STOP` → нуль одразу; `CRITICAL` → аварійна посадка |

## 9. Журнал і показники (FR-13, розд. 10)

`mission_logger` пише в `log/runs/<дата>_<маршрут>_<параметр>=<значення>/`:
- `events.csv` — час симуляції, стан, подія, точка, текст;
- `trajectory.csv` — еталонна позиція (`/odometry`), позиція SLAM, команда швидкості, мін. LiDAR;
- `plans.csv` — кожне планування (`PlannerStats`);
- `summary.json` — показники табл. 7: довжина запланованого шляху, пройдена відстань, час
  планування, розгорнуті клітини, кількість перебудов, горизонтальні/вертикальні та
  діагональні переходи, повороти після згладжування, час місії, мінімальна відстань,
  похибка кожної точки, успішність.

Скрипт аналізу (пізніше) зводить кілька `summary.json` у таблицю й графік для розд. 9 методички.

## 10. Вимоги та як ми їх виконаємо

### 10.1 Функціональні

| Код | Вимога (методичка) | Як виконуємо | Де | Перевірка |
|---|---|---|---|---|
| FR-1 | Автоматична перевірка готовності ArduPilot і потрібних тем та сервісів | стан `CHECK_READINESS`: список тем, TF і сервісів з параметрів + `prearm_check` | mission_manager, flight_interface | Т1; модульний тест автомата |
| FR-2 | GUIDED, arm, зліт на задану висоту | стани `ARMING`, `TAKEOFF` через `/uav/*` | mission_manager, flight_interface | Т1–Т2; вже перевірено `scripts/sitl_flight_check.py` |
| FR-3 | Одометрія, LiDAR, карта, TF | підписки `/odometry`, `/scan`, `/map`, TF `map→base_link` | safety_monitor, planner, path_monitor | Т1, `scripts/check_topics.sh` |
| FR-4 | Маршрут з ≥ 4 точок | YAML `config/routes/R04_v32.yaml` (5 точок), валідація при старті | mission_manager | модульний тест завантаження |
| FR-5 | Модель сусідства й евристика з варіанта | параметри `neighbors=4`, `heuristic=manhattan`, `heuristic_weight=1.0` | planner (`AStarPlanner`) | модульні тести A* |
| FR-6 | Шлях до поточної точки за алгоритмом варіанта | сервіс `/planning/plan_path`, A* на розширеній сітці | planner | модульні тести; Т2 |
| FR-7 | Рух шляхом зі зменшенням швидкості біля точки | v = clamp(k_p·d, min_speed, max_speed), d — відстань до цілі | path_follower | модульний тест профілю; журнал швидкостей |
| FR-8 | Контроль досягнення кожної точки з допуском | e (формула 8) ≤ `waypoint_tolerance`, запис e | mission_manager | модульний тест; Т2, Т5 |
| FR-9 | Перебудова після зміни карти чи блокування | path_monitor → `HOLD_BLOCKED` → скасування дії → `PLANNING` від поточної позиції | path_monitor, mission_manager | Т3, Т4 |
| FR-10 | Зупинка перед перешкодою за LiDAR | `stop_distance` → `SafetyStatus=STOP` → follower шле нуль | safety_monitor, path_follower | Т4; модульний тест |
| FR-11 | Автоматична посадка після останньої точки | `SELECT_WAYPOINT` без точок → `LANDING` | mission_manager | Т2 |
| FR-12 | Безпечний стан при втраті даних, тайм-ауті, відсутності шляху | `EMERGENCY_LANDING` / `FAILED_ON_GROUND` (розд. 7–8) | mission_manager, safety_monitor | модульні тести автомата; ручні збої (зупинка моста) |
| FR-13 | Журналювання станів, команд, помилок, результатів | mission_logger + `/mission/event` | mission_logger | файли в `log/runs/` |

### 10.2 Нефункціональні

| Код | Вимога (методичка) | Як виконуємо |
|---|---|---|
| NFR-1 | Повторний запуск без великої кількості команд | один скрипт: `scripts/run_mission.sh [сценарій]` запускає симуляцію, вузли й журнал; `scripts/stop_sim.sh` |
| NFR-2 | Параметри алгоритмів, маршруту, швидкості, допуску, відступу, тайм-аутів — у конфігурації | `config/*.yaml` + параметри ROS 2 (розд. 4.4), маршрути в `config/routes/` |
| NFR-3 | Запуск з репозиторію за інструкцією | `README.md`: вимоги, збирання `colcon build`, запуск, зупинка, тести; відносні шляхи |
| NFR-4 | Коректне завершення, без команд після посадки/помилки | кінцеві стани; сторожовий таймер у flight_interface; обробка SIGINT у всіх вузлах |
| NFR-5 | Незалежне тестування основних компонентів | логіка в `cw32_core` без ROS; вузли — тонкі обгортки |
| NFR-6 | Лише симуляція | ArduPilot лише SITL; flight_interface відмовляється працювати, якщо `/clock` немає (`use_sim_time`) |
| NFR-7 | Код за відповідальностями, не все в одному класі/файлі | окремі вузли (розд. 3) і модулі бібліотеки (розд. 11) |
| NFR-8 | Заміна алгоритму без змін керування місією й виконання | інтерфейс `PathPlanner` + реєстр + параметр `planner.algorithm` (розд. 6) |
| NFR-9 | Нові маршрути, сценарії, реакції на перешкоди без переписування | маршрути й сценарії — YAML; реакція на блокування — стратегія `BlockageStrategy` (базова: зупинка + перебудова) |
| NFR-10 | Обмежена відповідальність, мінімум дублювання | спільні утиліти (перетворення координат, час, QoS) в одному модулі; усі вузли їх використовують |
| NFR-11 | Модульні тести алгоритмів, карти, похибки, досягнення точок без симуляції | pytest для `cw32_core`: сітка, розширення, A*, згладжування, похибка, автомат |
| NFR-12 | Автоматизовані модульні тести | `tests/`, одна команда `scripts/run_tests.sh` (pytest + покриття) |

## 11. Запланована структура репозиторію

```
config/
  mission.yaml, planner.yaml, follower.yaml, safety.yaml   # параметри (розд. 4.4)
  experiments/tolerance_0.10.yaml, tolerance_0.40.yaml     # дослідження параметра
  scenarios/T3_static.yaml, T4_dynamic.yaml                # перешкоди для тестів
  routes/R04_original.yaml, R04_v32.yaml
src/
  cw32_core/            # Python, без ROS: grid, inflation, planners/, smoothing, geometry,
                        # waypoint_check, mission_fsm, metrics
  cw32_interfaces/      # msg/srv/action (ament_cmake)
  cw32_mission/         # вузли ROS 2 (ament_python) + launch/mission.launch.py
tests/                  # pytest для cw32_core
launch/, scripts/, docs/
```

## 12. Ризики й відкриті питання

- **Швидкодія:** RTF ≈ 0,35. Політ 63 м шляху (A*, до згладжування) з 0,8 м/с ≈ 80 с модельного
  часу ≈ 4 хв реального на один прогін.
- **Дрейф SLAM:** якщо `map` розійдеться з еталоном, похибка точки за `/odometry` зросте.
  Перевіряємо в Т2 порівнянням `trajectory.csv`.
- **Невідомі клітини:** на старті більша частина лабіринту невідома. Плануємо через них
  зі штрафом `unknown_cost`, а path_monitor за LiDAR перевіряє фактичний прохід (розд. 8.1).
- **LiDAR 2D на висоті польоту:** бачить лише стіни на рівні дрона; стіни в maze мають 4 м,
  тож для висоти 1,5 м це прийнятно.
- **Точки P3, P5 змінено** (`docs/route_changes.md`). При рівній довжині A* бік P3 обрано за
  меншою кількістю розгорнутих клітин — це правило треба погодити з керівником.
