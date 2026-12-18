# Дані для пояснювальної записки (варіант 32)

Зібрано 2026-12-18. Кожне число має файл-джерело. Шляхи — від кореня репозиторію.
Час польотів — модельний (секунди симуляції), якщо не сказано «реальний».
Десятковий роздільник — кома; у файлах-джерелах — крапка.

Позначення ідентифікаторів польотів (як в `docs/results/audit.md`):

| id | Етап | Каталог з журналами в репозиторії |
|---|---|---|
| T2_try5 | Т2, остання спроба першої серії (не зарахована) | `docs/results/T2/` |
| T2b_try1 | Т2, зарахований | `docs/results/T2_final/` |
| T3_try2 | Т3, зарахований | `docs/results/T3/` |
| T3_final | Т3, повтор на остаточному коді | `docs/results/T3/final/` |
| T4_try3 | Т4, зарахований | `docs/results/T4/` |
| T5_tol010 / 020 / 040 | Т5 | `docs/results/T5/tol010/`, `tol020/`, `tol040/` |
| video_flight1 / video_flight2 | репетиція відео (політ 1 без перешкод, політ 2 — Т4) | `docs/results/rehearsal/flight1/`, `flight2/` |

---

## 1. Вихідні дані варіанта 32

Джерело: `metodychka.pdf` (табл. 6, 9, 10, 11, розд. 6); `docs/design.md`, розд. 1.

| Параметр | Значення | Джерело |
|---|---|---|
| Маршрут | R04: (5,8; 0,8) → (8,2; 0,2) → (7,0; −0,8) → (5,2; −0,1) → (4,0; 0,8) | методичка, табл. 9 |
| Алгоритм | A: A*, манхеттенська евристика, 4 сусіди, вага h = 1,0 | табл. 10, 11 |
| Безпечний відступ | 0,6 м | табл. 11 |
| Гранична швидкість | 0,8 м/с | табл. 11 |
| Допустима помилка точки (базова) | 0,20 м | розд. 6 |
| Згладжування (базове) | до припинення змін | розд. 6 |
| Досліджуваний параметр | допустима помилка точки: 0,10; 0,20; 0,40 м | табл. 6, 11 |
| Абсолютні цілі | x = x0 − Δx, y = y0 − Δy (формули 3–4) | розд. 3 |

## 2. Зміна точок P3 і P5

Джерело: `docs/route_changes.md`; `docs/figures/R04_waypoints_maze.md`; `config/routes/R04_v32.yaml`,
`config/routes/R04_original.yaml`; скрипт `scripts/adjust_route.py`.

Умови: світ `maze.sdf`, старт (0,00; 0,00), відступ 0,60 м, сітка 0,05 м, A* 4 сусіди.
Підстава: уточнення викладача — точку на стіні змінюють до польоту й описують у записці.

Перевірка вихідного маршруту (`docs/figures/R04_waypoints_maze.md`):

| Точка | (Δx; Δy), м | (x; y), м | До стіни, м | Стіна | На стіні | Досяжна від старту |
|---|---|---|---|---|---|---|
| P1 | (5,8; 0,8) | (−5,80; −0,80) | 1,10 | Wall_5 | ні | так |
| P2 | (8,2; 0,2) | (−8,20; −0,20) | 1,10 | Wall_5 | ні | так |
| P3 | (7,0; −0,8) | (−7,00; 0,80) | −0,10 | Wall_5 | так | ні |
| P4 | (5,2; −0,1) | (−5,20; 0,10) | 1,10 | Wall_7 | ні | так |
| P5 | (4,0; 0,8) | (−4,00; −0,80) | −0,10 | Wall_7 | так | ні |

Відстань старту до найближчої стіни 0,90 м (Wall_8).

Правило зміни: зсув лише по x на 0,80 м від осі стіни, y без змін; стіна 0,20 м завтовшки,
тож до поверхні лишається 0,70 м > 0,60 м (`docs/route_changes.md`).

| Точка | Було (Δx; Δy) | Було (x; y) | Стало (Δx; Δy) | Стало (x; y) | До стіни стало, м | Бік |
|---|---|---|---|---|---|---|
| P3 | (7,00; −0,80) | (−7,00; 0,80), всередині Wall_5 (−0,10) | (7,80; −0,80) | (−7,80; 0,80) | 0,70 | −x |
| P5 | (4,00; 0,80) | (−4,00; −0,80), всередині Wall_7 (−0,10) | (4,80; 0,80) | (−4,80; −0,80) | 0,70 | −x |

Вибір боку зсуву (критерій — найкоротший шлях A* P1→P5; при рівності — менше розгорнутих клітин):

| Варіант | P3 x, м | P5 x, м | A* P1→P5, м | Розгорнуті клітини | Обрано |
|---|---|---|---|---|---|
| 1 | −7,80 | −4,80 | 38,40 | 20 738 | так |
| 2 | −7,80 | −3,20 | 49,10 | 27 343 | |
| 3 | −6,20 | −4,80 | 38,40 | 21 294 | |
| 4 | −6,20 | −3,20 | 49,10 | 27 899 | |

Сегменти нового маршруту (сирі 4-зв'язні шляхи A* без скорочення, на відомій карті світу):

| Сегмент | Довжина A*, м | Розгорнуті клітини |
|---|---|---|
| Старт → P1 | 25,10 | 19 440 |
| P1 → P2 | 18,70 | 12 170 |
| P2 → P3 | 1,40 | 29 |
| P3 → P4 | 17,00 | 8 512 |
| P4 → P5 | 1,30 | 27 |
| P1 → P5 | 38,40 | |
| Старт → P5 | 63,50 | |

Обмеження правила (з `docs/design.md`, розд. 12): вибір боку P3 при рівній довжині за кількістю
розгорнутих клітин треба погодити з керівником.

## 3. Параметри системи

Джерело: `config/mission.yaml` (номери рядків у дужках), `docs/design.md` розд. 4.3,
аргументи `launch/mission.launch.py`.

| Вузол | Параметр | Значення |
|---|---|---|
| усі | `safety_margin` (6), `tf_timeout` (7) | 0,6 м; 0,5 с |
| mission_manager | `flight_altitude` (20) | 1,5 м |
| | `waypoint_hold_time` (13), `hover_time` (14) | 1,0 с; 10 с |
| | тайм-аути готовності / arm / зльоту / ділянки / місії (15–19) | 120 / 30 / 60 / 180 / 900 с |
| | `replan_timeout` (21), `max_replans_per_segment` (22) | 15 с; 15 |
| | `hold_min_time` (23), `stop_speed` (24) | 1,5 с; 0,1 м/с |
| | `waypoint_tolerance` (launch) | 0,20 м (Т5: 0,10 / 0,40) |
| planner | `algorithm`, `neighbors`, `heuristic`, `weight` (28–31) | astar, 4, manhattan, 1,0 |
| | `occupied_threshold` (32), `unknown_cost` (33) | 51; 5,0 |
| | `smoothing` (34), `map_timeout` (35) | until_converged; 10 с |
| path_follower | `max_speed` (39), `min_speed` (40), `k_p` (41) | 0,8 м/с; 0,1 м/с; 0,8 |
| | `switch_radius` (42), `corner_speed` (43), `rate` (44) | 0,3 м; 0,4 м/с; 20 Гц |
| flight_interface | `cmd_timeout` (48), `rate` (49) | 0,5 с; 20 Гц |
| monitor | `critical_distance` (53), `warn_distance` (54) | 0,30 м; 0,45 м |
| | `corridor_half_width` (55), `lidar_lookahead` (56), `rate` (58) | 0,4 м; 2,0 м; 5 Гц |
| | тайм-аути scan / odom / map / status (59–62) | 1 / 1 / 10 / 2 с |
| | `max_slam_drift` (63), `block_tolerance` (64) | 0,3 м; 0,1 м |
| mission_logger | `trajectory_period` (68) | 0,2 с |
| obstacle_spawner | `size` (74), `height` (75) | 0,5 м; 2,5 м |
| planner (бібліотека) | `escape_radius` — пошук вільної клітини, якщо старт у зоні відступу (`src/cw32_core/cw32_core/pipeline.py`, `PlanningConfig`) | 1,0 м |

Сценарії (`config/scenarios/`): Т3 — статична перешкода в (−3,2; 5,7); Т4 — та сама статична
+ динамічна, seed 32, `dynamic_delay` 5,0 с безперервного руху.

Карта Cartographer: клітина 0,05 м, публікація раз на 1,0 с (`launch/cartographer.launch.py`,
аргументи `resolution`, `publish_period_sec`).

## 4. Архітектура (рисунки й таблиці)

Джерело: `docs/design.md`.

- Вузли (7): `mission_manager`, `planner`, `path_follower`, `flight_interface`, `monitor`,
  `mission_logger`, `obstacle_spawner` (розд. 3; `launch/mission.launch.py`, список `NODES`).
- Модулі бібліотеки `cw32_core` (10): geometry, route, grid, planners, smoothing, pipeline,
  follower, mission_fsm, obstacles, metrics (розд. 3).
- Теми — табл. розд. 4.1 (12 тем); сервіси — розд. 4.2; стани місії — розд. 7; обробка помилок — розд. 8.
- Власний інтерфейс `srv/PlanPath` (`src/cw32_interfaces/srv/PlanPath.srv`): start, goal →
  success, reason, path, plan_time_ms, expanded_cells, planned_length_m, raw_length_m,
  straight_moves, diagonal_moves, turns.

Обсяг коду (`wc -l`, 2026-12-18): `cw32_core` — 749 рядків в 11 файлах; `cw32_mission` — 831 рядок
у 10 файлах; тести — 514 рядків у 6 файлах.

## 5. Швидкодія симуляції

Джерело: `docs/performance.md` (заміри 2026-12-17, ВМ VirtualBox 4 vCPU, 6,0 ГіБ, без GPU).
Програмне середовище (`README.md`, розд. «Вимоги»): Ubuntu 22.04, ROS 2 Humble, ArduPilot з `ardupilot_gz`.

| Варіант | Вікна | RTF | ArduPilot |
|---|---|---|---|
| Крок 1 мс | так | 0,26 (висіння 0,28) | стабільно: СКВ висоти 0,007 м, нахил ≤ 0,4° |
| Прив'язка до ядер + крок 2 мс | так | 0,27 | не армиться |
| **Крок 1 мс (`fast:=true`)** | ні | **0,34–0,36** (висіння 0,33–0,35) | стабільно: СКВ 0,008 м, нахил ≤ 0,4° |
| Прив'язка до ядер + крок 2 мс | ні | 0,31 | не армиться |

Причина відмови кроку 2 мс: ArduCopter 4.8 вимагає частоту гіроскопа ≥ 1,8 × 400 Гц = 720 Гц,
а з кроком 2 мс IMU — 500 Гц. Раніше: 8 vCPU з гіпервізором Windows — RTF 0,013–0,035; 4 vCPU до
його вимкнення — ~0,12.

Ефективний RTF польотів з вікнами (репетиція, `docs/results/rehearsal/README.md`): політ 2 —
119,9 с моделі за 549,5 с реального часу ≈ 0,22.

## 6. Налаштування SLAM

Джерела: повідомлення коміту `e5383c6`; `config/cartographer/cartographer_2d.lua`;
`docs/results/T2/README.md`; `docs/results/T2_final/README.md`.

- Перша серія Т2 (спроба 5, до налаштування): розбіжність map−odom у точках 0,13 / 0,79 / 1,23 /
  2,70 / 3,37 м; похибка за `/odometry` 0,29 / 0,67 / 1,08 / 2,89 / 3,29 м при похибці за SLAM
  ≤ 0,198 м (`docs/results/T2/README.md`).
- Офлайн на записі сенсорів: максимальна розбіжність з `/odometry` 2,08 → 0,012 м
  (коміт `e5383c6`). Зміни: глобальну оптимізацію вимкнено (хибні замикання петель), сильні ваги
  одометрії без correlative scan matcher, без pose extrapolator (випередження 0,18 с).
- Онлайн у зарахованих польотах максимальна розбіжність 0,265–0,304 м (табл. 8), середня
  0,03–0,04 м (`docs/results/T3/README.md`: 0,037; `audit.md` розд. 2: 0,035; `docs/results/T5/README.md`: 0,03–0,04).

## 7. Перша серія Т2 (невдалі спроби)

Джерело: `docs/results/T2/README.md`.

| Спроба | Результат | Причина | Виправлення (коміт) |
|---|---|---|---|
| 1 | ABORTED, AP: Crash | ArduPilot для `base_link` не переводить y з FLU у FRD | `flight_interface` шле −vy (7d65285) |
| 2 | ABORTED, AP: Crash | запущено стару копію з `install/` | `run_mission.sh` збирає перед запуском (e94e2e1) |
| 3 | ABORTED, ліміт перебудов | монітор і планувальник по-різному округлювали точки на межах клітин | `path_blocked` через `segment_cells` (1b35a95) |
| 4 | ABORTED, ліміт перебудов | стіни на `/map` мали 54–64 < порогу 65; 6 перебудов > ліміту 5 | поріг 51 (4c95baa); ліміт 15 (bdbd17d) |
| 5 | COMPLETED за кадром map, фізично не виконано | дрейф Cartographer до 3,4 м | у серії — немає (ліміт спроб); далі коміти 0a3bbd8 (цілі в кадрі odom) і e5383c6 (налаштування SLAM) |

Т3: спроба 1 — UNKNOWN (не злетів, падіння `obstacle_spawner`, виправлення efeeb7d, 5841269)
(`docs/results/T3/README.md`). Т4: спроба 1 — ABORTED, ліміт перебудов (гістерезис 0,1 м, 592c52c);
спроба 2 — COMPLETED, але перешкода на пройденій частині шляху, не зараховано (aed2934)
(`docs/results/T4/README.md`).

## 8. Результати зарахованих польотів

Джерело: `summary.json` у відповідних каталогах (поля в дужках).

| Показник | T2b_try1 | T3_try2 | T3_final | T4_try3 | video_flight2 |
|---|---|---|---|---|---|
| Сценарій | T2_route | T3_static | T3_static | T4_dynamic | T4_dynamic |
| Результат (`result`, `success`) | COMPLETED, так | COMPLETED, так | COMPLETED, так | COMPLETED, так | COMPLETED, так |
| Похибка P1, м | 0,182 | 0,187 | 0,193 | 0,173 | 0,189 |
| Похибка P2, м | 0,182 | 0,199 | 0,198 | 0,176 | 0,194 |
| Похибка P3, м | 0,196 | 0,182 | 0,175 | 0,195 | 0,195 |
| Похибка P4, м | 0,180 | 0,196 | 0,190 | 0,166 | 0,162 |
| Похибка P5, м | 0,196 | 0,161 | 0,1996 | 0,194 | 0,199 |
| Запланована довжина (початкові плани), м (`planned_length_m`) | 49,00 | 48,95 | 49,05 | 49,02 | 48,94 |
| Пройдено, м (`travelled_m`) | 54,56 | 55,12 | 55,17 | 56,98 | 56,82 |
| Час планування сумарно, мс (`plan_time_ms_total`) | 3913 | 3902 | 12 021 | 3856 | 4913 |
| Макс. час одного плану, мс (`plan_time_ms_max`) | 627 | 537 | 2823 | 510 | 732 |
| Розгорнуті клітини, початкові плани (`expanded_cells`) | 111 472 | 110 014 | 110 303 | 108 815 | 108 511 |
| Розгорнуті клітини, усі плани | 508 482 | 470 914 | 426 785 | 490 344 | 453 766 |
| Перебудов (`replans`) | 8 | 11 | 8 | 10 | 9 |
| Гориз./верт. переходи (`straight_moves`) | 1149 | 1148 | 1148 | 1150 | 1148 |
| Діагональні переходи | 0 | 0 | 0 | 0 | 0 |
| Повороти (`turns`) | 25 | 25 | 25 | 25 | 25 |
| Час місії, с (`mission_time_s`) | 112,0 | 118,7 | 113,5 | 121,6 | 119,9 |
| Мін. відстань LiDAR, м (`min_distance_m`) | 0,497 | 0,551 | 0,520 | 0,551 | 0,545 |
| Макс. розбіжність SLAM, м (`max_slam_drift_m`) | 0,271 | 0,289 | 0,265 | 0,290 | 0,282 |

Додатково:
- Т3: статична перешкода 0,5 × 0,5 × 2,5 м у (−3,2; 5,7), створена при t = 2,5 с
  (`docs/results/T3/README.md`, `events.csv`); T3_final — найближче до краю 0,625 м (t = 48,34),
  `audit.md` розд. 5.
- Т4 (T4_try3): динамічна в (−1,637; 7,382) при t = 36,5 с, дрон за 1,46 м у (−0,197; 7,110);
  найближче до краю статичної 0,64 м, динамічної 0,60 м (`docs/results/T4/README.md`, `audit.md` розд. 2).
- Т4, хронологія реакції на динамічну перешкоду (`audit.md` розд. 2): поява 36,50 → блокування
  36,90 (LiDAR, 0,87 м) → зупинка 38,40 (v = 0,012 м/с) → новий шлях 38,50 / 38,70 (10 точок, 11,58 м) →
  ще 4 блокування до 46,90 → рух без блокувань з 48,60 → P1 о 72,2.
- T3_final: час планування 12 021 мс сумарно (в інших шести польотах аудиту 2,9–3,9 с), причина за журналами
  не встановлена (`audit.md` розд. 5).

## 9. Т5: вплив допустимої помилки точки

Джерела: `docs/results/T5/README.md`, `docs/results/T5/tol*/summary.json`; таблицю й графік будує
`scripts/t5_report.py`. Умови: маршрут без додаткових перешкод, свіжий запуск симуляції, старт (0; 0),
пресет fast, код коміту 3ceeef3 (`audit.md` розд. 3).

Маршрут і планування:

| Допуск, м | Довжина запланованого шляху, м | Час планування, мс (усі плани) | Макс. план, мс | Планів | Розгорнуті клітини (початкові) | Розгорнуті клітини (усі) | Гориз./верт. переходи | Діаг. | Повороти |
|---|---|---|---|---|---|---|---|---|---|
| 0,10 | 49,02 | 2869 | 514 | 11 | 111 391 | 379 834 | 1148 | 0 | 25 |
| 0,20 | 48,90 | 2895 | 507 | 11 | 110 742 | 374 784 | 1146 | 0 | 25 |
| 0,40 | 48,87 | 3359 | 607 | 11 | 111 213 | 374 449 | 1147 | 0 | 25 |

Політ:

| Допуск, м | P1 | P2 | P3 | P4 | P5 | Макс., м | Сер., м | Пройдено, м | Час місії, с | Перебудов | Мін. LiDAR, м | Макс. SLAM, м | Результат |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0,10 | 0,085 | 0,087 | 0,100 | 0,096 | 0,100 | 0,100 | 0,093 | 54,33 | 109,0 | 6 | 0,467 | 0,287 | COMPLETED |
| 0,20 | 0,156 | 0,192 | 0,183 | 0,169 | 0,196 | 0,196 | 0,179 | 54,19 | 107,7 | 6 | 0,488 | 0,269 | COMPLETED |
| 0,40 | 0,391 | 0,335 | 0,363 | 0,347 | 0,386 | 0,391 | 0,364 | 53,71 | 105,7 | 6 | 0,391 | 0,304 | COMPLETED |

Висновки з `docs/results/T5/README.md`: середня похибка — 93 / 90 / 91 % допуску; час і відстань
майже не змінюються (109,0 → 105,7 с, 54,3 → 53,7 м); перебудов однаково 6; мінімальна відстань
LiDAR з допуском не пов'язана (мінімум на відрізку старт → P1, t ≈ 43 с, біля кінця стіни (−1,0; 7,0)).

Зі збільшенням допуску місія коротшає з 109,0 до 105,7 с, тобто на 3 % (`T5/tol*/summary.json`).
Повтори на остаточному коді, допуск 0,20 м без перешкод: T5_tol020 — 107,7 с, репетиція відео
(video_flight1_20261218_044110) — 108,1 с, політ 1 з відео (video_flight1_20261218_164925) — 109,6 с
(`T5/tol020/summary.json`, `rehearsal/flight1/summary.json`, `video/flight1/summary.json`).
Розкид трьох повторів — 1,9 с: різниця між допусками 0,10 і 0,20 м (1,3 с) менша за нього,
а між 0,10 і 0,40 м (3,3 с) — більша.
T2b_try1 (112,0 с) літав на старішому коді, тому для порівняння не береться. Кожне значення
допуску літали один раз — одного польоту на значення замало для статистики.

## 10. Перевірки за журналами (audit)

Джерело: `docs/results/audit.md`.

- У всіх 7 польотах аудиту: 5 подій `waypoint` по черзі; порожній `/mission/active_path` у кожній
  точці; мінімальна швидкість під час утримання 0,002–0,042 м/с (розд. 1.2); посадка
  LANDING → COMPLETED, останній z = 0,195 м при стартовому 0,198 м (розд. 1.3).
- Параметри варіанта підтверджено журналами: «алгоритм astar, відступ 0.6 м», `diagonal_moves` = 0
  (розд. 1.4).
- **Мінімальна відстань LiDAR 0,39–0,55 м при відступі 0,6 м** (розд. 4): шлях проходить на
  0,57–0,61 м від стіни (дискретність 0,05 м); відхилення від шляху на повороті 0,09–0,19 м;
  гальмування після блокування на 0,67–0,81 м/с — ще 0,3–0,4 м. Критична відстань 0,30 м
  не досягалася; CRITICAL/EMERGENCY у польоті не було.
- **Швидкість** (розд. 1.4 і 6): команда `/uav/cmd_vel` — максимум 0,800 м/с, 0 з 1789 понад 0,8
  (репетиція, rosbag); фактична за `/odometry` — 0,901–0,913 м/с у 7 польотах аудиту, 0,917 м/с
  у репетиції; понад 0,8 м/с — 15–22 % часу в повітрі (16,2 % у репетиції). Причина — інерція
  (перерегулювання після стрибка команди 0 → 0,8 м/с).
- Т5: `max_slam_drift_m` 0,304 > порогу 0,3 м при допуску 0,40 — одиночний сплеск < 0,4 с між
  перевірками монітора (5 Гц), аварійного завершення не було (`docs/results/T5/README.md`).

## 11. Репетиція відео

Джерело: `docs/results/rehearsal/README.md`, `flight1/`, `flight2/`, `flight2/cmd_vel_stats.json`.

| | Політ 1 (без перешкод) | Політ 2 (статична + динамічна) |
|---|---|---|
| Результат | COMPLETED | COMPLETED |
| Похибки P1…P5, м | 0,188 / 0,178 / 0,197 / 0,197 / 0,193 | 0,189 / 0,194 / 0,195 / 0,162 / 0,199 |
| Час місії (модельний), с | 108,1 | 119,9 |
| Пройдено, м | 54,24 | 56,82 |
| Перебудов | 6 | 9 |
| Мін. LiDAR, м | 0,501 | 0,545 |
| Реальний час від arm до COMPLETED | 505 с ≈ 8,4 хв | 549,5 с ≈ 9,2 хв |
| Реальний час від команди до COMPLETED | 588 с ≈ 9,8 хв | 630,6 с ≈ 10,5 хв |
| Макс. командна швидкість | не записувалася | 0,800 м/с |

## 12. Тести

Джерело: `docs/results/tests.txt` (вивід `scripts/run_tests.sh` і `pytest --collect-only`).

- 67 тестів, усі пройдено (`67 passed`).
- За файлами: `test_follower_fsm_metrics.py` — 18, `test_geometry_route.py` — 17,
  `test_grid_planners.py` — 13, `test_obstacles.py` — 9, `test_pipeline_smoothing.py` — 10.
- Покриття `cw32_core` (рядки + гілки): 99 % (459 операторів, 2 не покрито; 214 гілок, 3 частково);
  усі модулі 100 %, крім `obstacles.py` — 96 %.
- Приклади змістовних тестів: `test_astar_matches_bfs_on_random_maps`,
  `test_world_cell_conversion_formulas_5_6`, `test_offsets_to_targets_formula_3_4`,
  `test_diagonal_corner_cutting_is_forbidden`, `test_fsm_failures[...]` (8 сценаріїв відмов),
  `test_block_tolerance_hysteresis`.
- Вузли `cw32_mission` модульними тестами не покриті (перевірено польотами).

## 13. Рисунки

| Файл | Що показує | Де використати |
|---|---|---|
| `docs/diagrams/architecture.png` | Структурна схема й обмін даними між вузлами ROS 2 | розд. 2 |
| `docs/diagrams/mission_states.png` | Автомат станів місії | розд. 2 |
| `docs/diagrams/planner_plugins.png` | Будова замінного планувальника (PathPlanner, реєстр) | розд. 2 |
| `docs/figures/R04_waypoints_maze.png` | Вихідний маршрут R04 у лабіринті, P3 і P5 на стінах | розд. 3, зміна маршруту |
| `docs/figures/R04_v32_route_astar.png` | Маршрут після зсуву P3, P5, шляхи A* і зона відступу 0,6 м | розд. 3 |
| `docs/figures/T2_try5_flight.png` | Невдала спроба 5 першої серії Т2 (дрейф SLAM) | розд. 3, проблеми |
| `docs/figures/T2_flight.png` | Т2 (T2b_try1): шляхи й фактична траєкторія | розд. 3, Т2 |
| `docs/figures/T3_flight.png`, `T3_final_flight.png` | Т3: обхід статичної перешкоди | розд. 3, Т3 |
| `docs/figures/T4_flight.png` | Т4: статична й динамічна перешкоди, замінені шляхи | розд. 3, Т4 |
| `docs/figures/T5_tolerance.png` | Т5: похибки в точках, час місії, пройдена відстань для 3 допусків | розд. 3, Т5 |
| `docs/figures/video_flight1_gazebo.png` | Вид Gazebo згори під час польоту 1 (t ≈ 40 с) | розд. 3, середовище |

Немає: знімків RViz з картою під час польоту та покадрових знімків ключових етапів (зліт,
поява перешкоди, посадка) — їх можна взяти з відео (`scripts/video_flight1.sh`, `video_flight2.sh`).

## 14. Джерела (відкрито й перевірено 2026-12-18)

| № | Джерело | URL | Що перевірено |
|---|---|---|---|
| 1 | Методичні вказівки до курсового проєкту, ВБ2.1, НУ «Львівська політехніка», 2026 | локальний файл `metodychka.pdf`, URL немає | прочитано повністю |
| 2 | Hart P., Nilsson N., Raphael B. A Formal Basis for the Heuristic Determination of Minimum Cost Paths // IEEE Trans. Systems Science and Cybernetics. 1968. Vol. 4, No. 2. P. 100–107. DOI 10.1109/TSSC.1968.300136 | https://doi.org/10.1109/TSSC.1968.300136 (дані з https://api.crossref.org/works/10.1109/TSSC.1968.300136) | бібліографію — за Crossref; сторінка IEEE Xplore не відкрилася |
| 3 | Patel A. J. Introduction to the A* Algorithm. Red Blob Games, 2014 (оновлено 2026) | https://www.redblobgames.com/pathfinding/a-star/introduction.html | відкрито |
| 4 | Macenski S., Foote T., Gerkey B., Lalancette C., Woodall W. Robot Operating System 2: Design, architecture, and uses in the wild // Science Robotics. 2022. Vol. 7, No. 66. eabm6074. DOI 10.1126/scirobotics.abm6074 | https://arxiv.org/abs/2211.07752 | arXiv і Crossref; science.org повернув 403 |
| 5 | ROS 2 documentation (джерела, репозиторій ros2/ros2_documentation) | https://github.com/ros2/ros2_documentation | відкрито; docs.ros.org блокує автоматичний доступ |
| 6 | Getting Started with Gazebo. Gazebo Harmonic documentation | https://gazebosim.org/docs/harmonic/getstarted/ | відкрито |
| 7 | SITL Simulator (Software in the Loop). ArduPilot Dev documentation | https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html | відкрито |
| 8 | ROS 2. ArduPilot Dev documentation | https://ardupilot.org/dev/docs/ros2.html | відкрито |
| 9 | ROS 2 with Gazebo. ArduPilot Dev documentation | https://ardupilot.org/dev/docs/ros2-gazebo.html | відкрито |
| 10 | ArduPilot/ardupilot_gz (GitHub) | https://github.com/ArduPilot/ardupilot_gz | відкрито; є `iris_maze` |
| 11 | Guided Mode. ArduPilot Copter documentation | https://ardupilot.org/copter/docs/ac2_guidedmode.html | відкрито |
| 12 | Hess W., Kohler D., Rapp H., Andor D. Real-time loop closure in 2D LIDAR SLAM // 2016 IEEE ICRA. P. 1271–1278. DOI 10.1109/ICRA.2016.7487258 | https://doi.org/10.1109/ICRA.2016.7487258 (дані з https://api.crossref.org/works/10.1109/ICRA.2016.7487258) | Crossref; IEEE Xplore не відкрився |
| 13 | Cartographer ROS Integration (документація) | https://google-cartographer-ros.readthedocs.io/en/latest/ | відкрито |
| 14 | Algorithm walkthrough for tuning. Cartographer ROS | https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html | відкрито |
| 15 | Cartographer SLAM with ROS 2 in SITL. ArduPilot Dev documentation | https://ardupilot.org/dev/docs/ros2-cartographer-slam.html | відкрито |
| 16 | nav_msgs/msg/OccupancyGrid.msg, ros2/common_interfaces, гілка humble | https://github.com/ros2/common_interfaces/blob/humble/nav_msgs/msg/OccupancyGrid.msg | відкрито |
| 17 | heapq — Heap queue algorithm. Python documentation | https://docs.python.org/3/library/heapq.html | відкрито |
| 18 | pytest documentation | https://docs.pytest.org/en/stable/ | відкрито |
| 19 | Coverage.py documentation | https://coverage.readthedocs.io/ | відкрито |

---

## 15. Т1: базовий запуск (пробний запуск перед відео)

Джерело: `docs/results/T1/` (`check_topics.txt`, `services_tf.txt`, `summary.json`, `events.csv`, `README.md`).
Запуск 2026-12-18, `mode:=hover video:=true`, run_id `T1_hover_20261218_103700`.

`scripts/check_topics.sh` (дрон на землі): РЕЗУЛЬТАТ «усе OK», код виходу 0.

| Перевірка | Значення | Мінімум | Результат |
|---|---|---|---|
| RTF | 0,18 | > 0 | OK |
| `/scan` | 10,0 sim-Гц (1,80 реальн.) | 8 | OK |
| `/odometry` | 46,1 sim-Гц (8,29 реальн.) | 20 | OK |
| `/imu` | 980,9 sim-Гц (176,56 реальн.) | 50 | OK |
| `/tf` | 87,1 sim-Гц (15,67 реальн.) | 20 | OK |
| `/map` | 1,00 Гц (реальний час) | 0,5 | OK |
| `/ap/v1/pose/filtered` | 31,6 sim-Гц (5,68 реальн.) | 5 | OK |
| `/scan` frame_id | base_scan | — | OK |
| `/odometry` frame → child | odom → base_link | — | OK |
| `/map` | 200 × 170 клітин, 0,050 м/клітину | — | OK |
| Теми `/ap/v1/*` | 18 шт. | > 0 | OK |
| TF map→odom, odom→base_link, base_link→base_scan, map→base_link | є | — | OK |

Сервіси ArduPilot (`services_tf.txt`, 6 шт.): `/ap/v1/arm_motors` (ArmMotors),
`/ap/v1/experimental/takeoff` (Takeoff), `/ap/v1/mode_switch` (ModeSwitch), `/ap/v1/prearm_check`
(std_srvs/Trigger), `/ap/v1/get_parameters`, `/ap/v1/set_parameters`.

TF під час зависання (`services_tf.txt`): дерево map → odom → base_link → {base_scan, imu_link, rotor_0…3};
частоти за часом симуляції: map→odom 11,4 Гц, odom→base_link 51,4 Гц, від base_link 22,0 Гц.
Зсув base_link → base_scan 0,075 м по z. odom→base_link z = 1,690 м (висота польоту),
map→odom z = −1,692 м, тому map→base_link z ≈ 0: Cartographer 2D будує карту в площині й не
передає висоту в кадр map. Горизонтальний зсув map→base_link 0,001 / 0,003 м.

Політ hover (`summary.json`, `events.csv`, модельний час): ARMING 12,3 с → TAKEOFF 14,3 → HOVERING 19,3 →
LANDING 29,3 → COMPLETED 34,9; `mission_time_s` 20,6; пройдено 0,043 м; мін. відстань LiDAR 0,893 м;
макс. розбіжність SLAM 0,011 м; `result` COMPLETED.
