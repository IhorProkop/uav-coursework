# Автономне керування БпЛА у симуляції - курсовий проєкт

Дисципліна: Програмно-апаратне забезпечення систем рухомих об'єктів.

Варіант 17:

| Параметр | Значення |
|---|---|
| Маршрут | R03: (4,6; 1,4) -> (7,0; 0,5) -> (8,2; -0,1) -> (6,4; -1,4) -> (4,6; -0,4) |
| Цілі | x = x0 - Δx, y = y0 - Δy |
| Старт у світі `maze` | (8,4; 1,8) |
| Алгоритм | A*, манхеттенська евристика, 4 сусіди, вага 1,0 |
| Безпечний відступ | 0,6 м |
| Гранична швидкість | 0,6 м/с |
| Допустима помилка точки | 0,20 м (базове значення) |
| Згладжування | до припинення змін |
| Досліджуваний параметр | допустима помилка: 0,10; 0,20; 0,40 м |

## Вимоги

- Ubuntu 22.04 (перевірено у WSL2 з WSLg), Python 3.10.
- ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL з DDS-інтерфейсом, робочий простір
  `ardupilot_gz` (пакети `ardupilot_gz_bringup`, `ardupilot_gazebo`, `ardupilot_sitl`,
  `micro_ros_agent`).
- Cartographer для ROS 2, RViz 2.
- Python: numpy, PyYAML, matplotlib, pytest, pytest-cov.

## Встановлення середовища

1. ROS 2 Humble, Gazebo Harmonic і робочий простір ArduPilot встановлюються за офіційними
   інструкціями ArduPilot для ROS 2 і Gazebo:
   - https://ardupilot.org/dev/docs/ros2.html
   - https://ardupilot.org/dev/docs/ros2-gazebo.html

   Набір репозиторіїв: `Tools/ros2/ros2.repos` з ArduPilot і `ros2_gz.repos` з
   `ardupilot_gz`. За замовчуванням скрипти очікують робочий простір у `~/ardu_ws`; інше
   розташування задається змінною `ARDU_WS`.

2. Додаткові пакети:

```bash
sudo apt install ros-humble-cartographer-ros ros-humble-rviz2 \
  python3-numpy python3-yaml python3-matplotlib python3-pytest python3-pytest-cov
```

3. Перевірка: `source ~/ardu_ws/install/setup.bash && ros2 pkg prefix ardupilot_gz_bringup`.

Усі шляхи скрипти обчислюють відносно кореня репозиторію та змінних `HOME`/`ARDU_WS`
(`scripts/env.sh`).

## Збирання

```bash
./scripts/build.sh
```

Пакет збирається в `build/` та `install/` у корені репозиторію. Після зміни коду або
конфігурації пакет потрібно зібрати повторно.

## Запуск сценаріїв

Одна команда піднімає Gazebo (світ `maze`, дрон у (8,4; 1,8), 2D LiDAR), ArduPilot SITL,
DDS-агент, Cartographer і всі вузли місії. Сценарій обирається файлом параметрів
`config/scenarios/<сценарій>.yaml`. Після завершення місії система зупиняється сама.

| Код | Команда | Що відбувається |
|---|---|---|
| Т1 | `./scripts/run_scenario.sh t1_readiness` | перевірка тем, сервісів, TF і pre-arm без польоту |
| Т2 | `./scripts/run_scenario.sh t2_route` | повний політ R03 і посадка |
| Т3 | `./scripts/run_scenario.sh t3_static_obstacle` | перешкода (2,6; 0,85) створюється до зльоту |
| Т4 | `./scripts/run_scenario.sh t4_dynamic_obstacle` | перешкода (6,1; 1,1) з'являється під час польоту |
| Т4 | `./scripts/run_scenario.sh t4_dynamic_obstacle --obstacle X Y` | те саме, координати перешкоди задаються (світ Gazebo, м) |
| Т5 | `./scripts/run_t5.sh` | три польоти з допуском 0,10 / 0,20 / 0,40 м |

Аварійні сценарії. Для них очікуваний результат - не виконання місії, а безпечне
завершення: аварійна посадка (режим LAND), підтвердження посадки, припинення команд
швидкості. У `summary.json` це записано полями `expected_outcome: safe_abort` і
`expectation_met`.

| Код | Команда | Що відбувається |
|---|---|---|
| А1 | `./scripts/run_scenario.sh e1_no_path` | на ділянці до P1 чотири перешкоди перекривають прохід під стіною x = 5; шляху немає, тайм-аут перебудови, аварійна посадка |
| А2 | `./scripts/run_scenario.sh e2_lidar_loss` | на ділянці P1 -> P2 вузол `sensor_gate` перестає передавати дані LiDAR; аварійна посадка через відсутність свіжих даних |
| А3 | `./scripts/run_scenario.sh e3_critical_distance` | під час утримання в P1 перед дроном з'являється стовпчик 4x4 см ближче за критичну відстань 0,3 м; аварійна посадка |

Додаткові ключі `run_scenario.sh`:

- `--gui` - вікно Gazebo;
- `--rviz` - RViz з картою, перешкодами з відступом, LiDAR, шляхом і маршрутом;
- `--keep-sim` - не зупиняти систему після завершення місії;
- `--timeout S` - граничний час запуску, с (за замовчуванням 1500).

Перешкоду можна створити вручну в будь-який момент (координати світу Gazebo):

```bash
./scripts/spawn_obstacle.sh 6.1 1.1
```

Зупинка всіх процесів (симулятор, SITL, Cartographer, вузли):

```bash
./scripts/stop_all.sh
```

## Результати експериментів

Кожен запуск записує дані в `experiments/<сценарій>/<дата_час>/`:

- `summary.json` - параметри, готовність, цілі, показники (таблиця 7 методички), точки,
  плани, перешкоди, зупинки безпеки, результат;
- `telemetry.csv` - телеметрія з кроком 0,2 с;
- `events.jsonl` - події місії;
- `map.pgm`, `map.yaml` - карта SLAM на момент завершення;
- `route_map.png` - карта з маршрутом, планами, перебудовами і фактичною траєкторією.

Зведені таблиці та графіки:

```bash
./scripts/build_report.sh
```

Створює в `experiments/`:

- `summary_all_runs.csv` - усі запуски; колонка `group`: `nominal` (Т1-Т5) або
  `emergency` (А1-А3), аварійні сценарії йдуть окремою групою після штатних;
- `report_tables.md` - таблиці для пояснювальної записки (зведення, Т1-Т5, аварійні
  сценарії), побудовані з `summary.json`, `events.jsonl` і `telemetry.csv`;
- `t5_tolerance_table.csv`, `t5_waypoint_errors.png`, `t5_metrics.png` - дослідження
  допустимої помилки;
- `t2_route_speed.png`, `t4_dynamic_obstacle_speed.png` - профілі швидкості;
- `obstacle_clearance.png` - відстань до перешкоди в Т3 і Т4 у часі;
- `emergency_timeline.png` - швидкість і висота в аварійних сценаріях.

Журнали запусків (вивід усіх процесів) - у `log/runs/`, робочі файли SITL - у `log/sitl/`.

## Тести

Запуск однією командою з кореня репозиторію (ROS 2 і симулятор не потрібні):

```bash
./scripts/run_tests.sh
```

Скрипт один раз запускає pytest (582 тести) з вимірюванням покриття всього пакета і
виводить два показники: покриття `uav_mission.core` і покриття всього пакета
`uav_mission`, а також розбивку за підпакетами. Покриття рахується за рядками і гілками
разом.

| Частина пакета | Що містить | Покриття модульними тестами |
|---|---|---|
| `core/` | уся логіка без ROS: карта, відступ, A*, згладжування, супровід, безпека, перебудова, стани місії, рішення в обробниках станів, політика повторів сервісів, тригери, підсумки запуску | 100% (рядки і гілки) |
| `reporting/` | зведені таблиці, таблиці для записки, графіки | 100% рядків, 99% разом з гілками |
| `ros_support/` | параметри ROS, перетворення повідомлень, TF, виклики сервісів, запуск вузлів | 0% |
| `nodes/` | вузли ROS 2 (підписки, публікації, таймери) | 0% |
| увесь пакет | | 70% |

`ros_support/` і `nodes/` залежать від rclpy, повідомлень ROS 2, TF і запущеного
ArduPilot; модульними тестами вони не покриваються і заглушками rclpy не підміняються.
Ці модулі - тонкі обгортки: рішення в них ухвалюють функції й класи з `core/`, а самі
вузли перевіряються інтеграційно сценаріями Т1-Т5 і А1-А3 у симуляції (результати в
`experiments/`). Точні числа див. у виводі `./scripts/run_tests.sh`.

## Архітектура

```
Gazebo (maze, iris + LiDAR) --/scan, /odometry, TF odom->base_link--> Cartographer --/map, TF map->odom-->
ArduPilot SITL <--DDS /ap/v1/*--> вузли місії

mission_manager  стани місії, готовність, режими, зліт, цілі, посадка, аварійна посадка
planner          A* на карті з відступом + шар перешкод з LiDAR, перевірка і перебудова шляху
path_follower    супровід шляху, команди швидкості /ap/v1/cmd_vel
safety_monitor   контроль свіжості даних і відстані до перешкод
mission_logger   JSON, CSV, карта і графік маршруту для кожного запуску
obstacle_injector  створення перешкод у Gazebo для Т3, Т4, А1, А3
sensor_gate      ретранслятор теми для сценарію А2 (у решті сценаріїв вимкнений)
```

Обмін між вузлами - лише стандартні типи повідомлень:

| Тема | Тип | Від -> до |
|---|---|---|
| `/mission/state` | std_msgs/String (JSON) | manager -> усі |
| `/mission/goal` | geometry_msgs/PoseStamped | manager -> planner |
| `/mission/route` | nav_msgs/Path | manager -> logger, RViz |
| `/mission/events`, `/mission/waypoint_result` | std_msgs/String (JSON) | manager, injector -> logger |
| `/planner/path` | nav_msgs/Path | planner -> follower, manager |
| `/planner/plan_info`, `/planner/status` | std_msgs/String (JSON) | planner -> manager, logger |
| `/planner/replan_request` | std_msgs/Empty | manager -> planner |
| `/planner/planning_grid` | nav_msgs/OccupancyGrid | planner -> RViz |
| `/follower/status`, `/safety/status` | std_msgs/String (JSON) | follower, safety -> manager, logger |

Планування ведеться в системі `map`, положення дрона - з TF `map -> base_link`.
Висота береться з `/ap/v1/pose/filtered`. Команди швидкості надсилаються в системі `map`
(осі збігаються зі світом Gazebo).

## Конфігурація

- `config/mission_base.yaml` - усі параметри вузлів (теми, сервіси, системи координат,
  маршрут, планування, рух, безпека, тайм-аути). Вузли не мають значень за замовчуванням:
  відсутній параметр зупиняє вузол з переліком того, чого бракує.
- `config/scenarios/*.yaml` - відмінності сценарію від базових параметрів.
- `config/simulation.yaml` - світ і початкове положення дрона.
- `config/cartographer.lua` - налаштування Cartographer 2D.

Параметри, що забезпечують фактичний відступ від перешкод (базовий відступ варіанта
`planning.safety_margin: 0.6` не змінюється):

| Параметр | Значення | Призначення |
|---|---|---|
| `planning.safety_margin` | 0,6 м | безпечний відступ варіанта |
| `planning.tracking_allowance` | 0,1 м | запас на похибку супроводу; перешкоди на сітці планування розширюються на `safety_margin + tracking_allowance` = 0,7 м |
| `motion.lookahead_distance` | 0,5 м | точка наведення на прямих ділянках |
| `motion.corner_lookahead_distance` | 0,15 м | біля повороту точка наведення не заходить за поворот далі, ніж на це значення, тож траєкторія майже не зрізає кут |
| `planning.start_escape_distance` | 0,8 м | радіус пошуку вільної клітини, якщо дрон опинився всередині зони відступу (наприклад, перешкода з'явилася ближче за відступ); перший відрізок шляху веде від перешкоди і не перетинає її, у журнал пишеться подія `safety_margin_escape` |

Параметри аварійних сценаріїв:

| Параметр | Призначення |
|---|---|
| `experiment.expected_outcome` | `mission_success` (Т1-Т5) або `safe_abort` (А1-А3) |
| `obstacles.trigger` | `at_start`, `on_leg` (після `trigger_distance` м на ділянці `trigger_leg`), `on_hold` (під час утримання в точці `trigger_leg`) |
| `obstacles.placement` | `world` - координати світу Gazebo; `relative_to_drone` - зміщення від поточного положення дрона |
| `sensor_gate.gate.*` | вхідна і вихідна теми, тип повідомлень, умова, після якої тема перестає передаватися |
| `mission_manager.timeouts.landed_confirmation` | скільки секунд автопілот має повідомляти "не в польоті", щоб посадку вважати підтвердженою |

## Структура

```
scripts/                    збирання, запуск, зупинка, тести, звіт
src/uav_mission/
  config/                   параметри, сценарії, Cartographer
  launch/                   mission.launch.py (усе разом), slam.launch.py
  rviz/                     конфігурація RViz
  uav_mission/core/         логіка без ROS: карта, відступ, A*, згладжування, супровід,
                            безпека, перебудова, стани місії і рішення в них, повтори
                            сервісів, тригери, показники, підсумки запуску
  uav_mission/ros_support/  параметри, повідомлення, TF, виклики сервісів, запуск вузлів
  uav_mission/nodes/        вузли ROS 2
  uav_mission/reporting/    графіки, зведені таблиці, таблиці для записки
  test/                     модульні тести core і reporting
experiments/                результати запусків
```

## Джерела та запозичені фрагменти

- `config/cartographer.lua` створено на основі `ardupilot_ros/config/cartographer.lua`
  (https://github.com/ArduPilot/ardupilot_ros); змінено `published_frame` і
  `provide_odom_frame`, щоб Cartographer публікував лише `map -> odom`.
- `launch/slam.launch.py` повторює схему `ardupilot_ros/launch/cartographer.launch.py`
  (вузли `cartographer_node` та `cartographer_occupancy_grid_node`).
- Симуляція запускається через `ardupilot_gz_bringup/launch/iris_maze.launch.py`
  (https://github.com/ArduPilot/ardupilot_gz) без змін.
- Виклики сервісів ArduPilot DDS (`/ap/v1/mode_switch`, `/ap/v1/arm_motors`,
  `/ap/v1/experimental/takeoff`, `/ap/v1/prearm_check`) зроблено за документацією
  ArduPilot для ROS 2 і за прикладом з лабораторної роботи 2 курсу.
- Створення перешкод - сервіс Gazebo `/world/<світ>/create` (документація gz-sim).
