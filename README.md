# Курсовий проєкт, варіант 8

## Вимоги

- Ubuntu 24.04 (WSL2)
- ROS 2 Jazzy, Gazebo Harmonic
- робочий простір ArduPilot `~/ardu_ws` з пакетами `ardupilot_gz`, `ardupilot_gazebo`, `ardupilot_sitl`
- `sudo apt install ros-jazzy-slam-toolbox python3-pytest-cov`
- MAVProxy у virtualenv `~/venv-ardupilot`

## Складання

```
./scripts/build.sh
```

## Запуск

```
./scripts/fly.sh
STATIC_OBSTACLE="2.0 0.5" ./scripts/fly.sh
STATIC_OBSTACLE="2.0 0.5" ./scripts/fly.sh dynamic_obstacle:=true
```

## Зупинка

```
./scripts/stop_all.sh
```

## Перевірка

```
./scripts/run_tests.sh
```

## Використані джерела

- `src/maze_flight/config/slam.yaml` адаптовано з `slam_toolbox/config/mapper_params_online_async.yaml` (пакет slam_toolbox)
- світ лабіринту та модель дрона: пакет `ardupilot_gz` (`iris_maze.launch.py`), підключається як залежність
- алгоритм Дейкстри: Dijkstra E. W. A note on two problems in connexion with graphs, 1959
- рух за шляхом (pure pursuit): Coulter R. C. Implementation of the Pure Pursuit Path Tracking Algorithm, CMU-RI-TR-92-01, 1992
