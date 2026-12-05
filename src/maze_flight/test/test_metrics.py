import json
import os

import pytest

from maze_flight.metrics import MissionLogger


class FakeClock:

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def plan(reason, goal, length, expanded=100, time_ms=10.0):
    return {"reason": reason, "goal_index": goal, "found": True, "length": length,
            "expanded": expanded, "plan_time_ms": time_ms, "straight": 5, "diagonal": 2,
            "turns": 1, "points": 3}


def test_logger_summary(tmp_path):
    clock = FakeClock()
    log = MissionLogger(str(tmp_path), "run1", clock=clock)
    log.mission_start = 0.0
    log.add_plan(plan("new_goal", 0, 5.0))
    log.add_plan(plan("blocked", 0, 6.0, 200, 20.0))
    log.add_plan(plan("new_goal", 1, 3.0))
    log.update_distance((0.0, 0.0, 2.0))
    log.update_distance((3.0, 4.0, 2.0))
    log.update_lidar(1.5)
    log.update_lidar(None)
    log.update_lidar(0.9)
    log.add_waypoint(1, (1.0, 1.0), (1.1, 1.0, 2.0), 0.1)
    log.add_waypoint(2, (2.0, 2.0), (2.0, 2.15, 2.0), 0.15)
    clock.t = 120.0
    log.mission_end = clock()
    log.event("FOLLOW", "test")
    log.sample((1.0, 2.0, 2.0), (0.1, 0.0), None, "FOLLOW")
    data = log.save_summary({"safety_margin": 0.7}, True, "ok")
    log.close()

    assert data["planned_length_m"] == 8.0
    assert data["final_planned_length_m"] == 9.0
    assert data["travelled_m"] == 5.0
    assert data["replans"] == 1
    assert data["expanded_cells_total"] == 400
    assert data["expanded_cells_first_plans"] == 200
    assert data["plan_time_ms_mean"] == pytest.approx(13.3)
    assert data["min_lidar_m"] == 0.9
    assert data["mission_time_s"] == 120.0
    assert data["max_waypoint_error_m"] == 0.15
    assert data["straight_moves"] == 10
    assert data["diagonal_moves"] == 4

    with open(os.path.join(tmp_path, "run1", "summary.json")) as f:
        assert json.load(f)["success"] is True
    assert os.path.exists(os.path.join(tmp_path, "run1", "events.csv"))
    assert os.path.exists(os.path.join(tmp_path, "run1", "telemetry.csv"))


def test_empty_summary(tmp_path):
    log = MissionLogger(str(tmp_path), "run2")
    data = log.summary({}, False, "no data")
    log.close()
    assert data["mission_time_s"] is None
    assert data["plan_time_ms_mean"] is None
    assert data["min_lidar_m"] is None
    assert data["mean_waypoint_error_m"] is None


def test_save_map_and_paths(tmp_path):
    from types import SimpleNamespace
    info = SimpleNamespace(width=2, height=1, resolution=0.1,
                           origin=SimpleNamespace(position=SimpleNamespace(x=-1.0, y=-2.0)))
    msg = SimpleNamespace(info=info, data=[0, 100])
    log = MissionLogger(str(tmp_path), "run3")
    log.save_map_and_paths(msg, [{"goal_index": 0, "points": [[0, 0], [1, 1]]}], [(1.0, 1.0)])
    log.save_map_and_paths(None, [], [])
    log.close()
    with open(os.path.join(tmp_path, "run3", "map_and_paths.json")) as f:
        data = json.load(f)
    assert data["targets"] == []
    assert "map" not in data
