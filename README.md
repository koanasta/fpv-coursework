# Автономний політ дрона в лабіринті (курсовий проєкт, варіант 8)

Gazebo Harmonic + ArduPilot SITL + ROS 2 Jazzy + slam_toolbox.

| Параметр | Значення |
|---|---|
| Маршрут | R08 |
| Алгоритм | Dijkstra, 8 сусідів, h = 0 |
| Безпечний відступ | 0,7 м |
| Гранична швидкість | 0,7 м/с |
| Допустима похибка точки | 0,20 м |
| Досліджуваний параметр | безпечний відступ (0,6 / 0,7 / 0,8 м) |

## Зміни маршруту

Координати рахуються як `x0 + Δx`, `y0 + Δy` (параметр `axis_direction: 1.0`), бо в напрямку `x0 − Δx` дрон одразу впирається в стіну Wall_9 (x = −1).

Точки, ближчі за 0,9 м до стіни (максимальний відступ 0,8 м + одна клітинка карти), перенесені до польоту:

| Точка | Початкова (Δx; Δy) | Використана (Δx; Δy) | Причина |
|---|---|---|---|
| P1 | (5,8; 1,4) | (5,8; 1,4) | без змін |
| P2 | (8,2; 0,5) | (8,2; 0,5) | без змін |
| P3 | (7,0; −0,4) | (7,0; 0,0) | 0,5 м до Wall_8 |
| P4 | (5,2; −1,1) | (5,2; 0,0) | точка на Wall_8 |
| P5 | (4,0; −0,1) | (4,0; 0,0) | 0,8 м до Wall_8 |

## Вимоги

- Ubuntu 24.04 (WSL2)
- ROS 2 Jazzy, Gazebo Harmonic
- робочий простір ArduPilot `~/ardu_ws` з пакетами `ardupilot_gz`, `ardupilot_gazebo`, `ardupilot_sitl`
- `sudo apt install ros-jazzy-slam-toolbox python3-pytest-cov`
- MAVProxy у virtualenv `~/venv-ardupilot` (скрипти активують його автоматично, якщо він є)

## Збирання

```
./scripts/build.sh
```

## Запуск

Повний політ однією командою (симулятор, SLAM, планувальник, місія, автоматична зупинка після посадки):

```
./scripts/fly.sh
```

Зі статичною перешкодою (ставиться до зльоту, координати в метрах від старту):

```
STATIC_OBSTACLE="2.0 0.5" ./scripts/fly.sh run_tag:=t3_static
```

Зі статичною і динамічною перешкодою (динамічна з'являється у випадковому місці на поточному шляху під час польоту до точки `obstacle_goal`):

```
STATIC_OBSTACLE="2.0 0.5" ./scripts/fly.sh dynamic_obstacle:=true run_tag:=t4_dynamic
```

Для запису відео (вікно Gazebo з камерою, що стежить за дроном, і RViz з картою та шляхом):

```
GUI=true ./scripts/fly.sh rviz:=true run_tag:=video_base
GUI=true STATIC_OBSTACLE="2.0 0.5" ./scripts/fly.sh rviz:=true dynamic_obstacle:=true obstacle_delay:=3.0 run_tag:=video_obstacles
```

Інший безпечний відступ:

```
STATIC_OBSTACLE="2.0 0.5" ./scripts/fly.sh safety_margin:=0.6 run_tag:=margin_06
```

Запуск по частинах у двох терміналах:

```
./scripts/start_sim.sh
./scripts/run_mission.sh
```

Ручне додавання перешкоди під час польоту:

```
source scripts/setup_env.sh
ros2 run maze_flight spawn_obstacle 4.0 1.0
```

## Зупинка

```
./scripts/stop_all.sh
```

## Результати

Кожен запуск зберігається в `results/<дата>_<run_tag>/`:

- `events.csv` — журнал станів і подій
- `telemetry.csv` — положення, команди швидкості, відстань LiDAR
- `summary.json` — показники місії
- `map_and_paths.json` — карта SLAM і всі шляхи

Графік карти з маршрутом:

```
python3 scripts/plot_run.py results/<папка запуску>
```

## Структура

```
src/maze_flight/
  maze_flight/
    grid_map.py      карта, перетворення координат, розширення перешкод
    planners.py      Dijkstra (і A* для заміни алгоритму)
    path_tools.py    скорочення і згладжування шляху, метрики шляху
    route.py         маршрут і перевірка досягнення точок
    follower.py      команди швидкості для руху за шляхом
    safety.py        перевірки LiDAR і тайм-аутів
    metrics.py       журнал і показники місії
    obstacles.py     вибір місця і створення перешкоди
    planner_node.py  ROS 2 вузол планувальника
    mission_node.py  ROS 2 вузол місії (стани, зліт, рух, посадка)
    obstacle_spawner.py  ROS 2 вузол динамічної перешкоди
  launch/
    mission.launch.py
  config/
    params.yaml      параметри вузлів (безпечний відступ, гранична швидкість і режим
                     згладжування задаються аргументами launch: safety_margin,
                     max_speed, smoothing; базові значення 0.7, 0.7, until_no_change)
    route_r08.yaml   маршрут варіанта
    slam.yaml        параметри slam_toolbox
  test/              модульні тести
scripts/             скрипти запуску
```

## Тести

```
./scripts/run_tests.sh
```
