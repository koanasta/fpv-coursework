import csv
import json
import math
import os
import time


class MissionLogger:

    def __init__(self, results_dir, run_name, clock=time.monotonic):
        self.clock = clock
        self.run_dir = os.path.join(results_dir, run_name)
        os.makedirs(self.run_dir, exist_ok=True)
        self.events_file = open(os.path.join(self.run_dir, "events.csv"), "w", newline="")
        self.events = csv.writer(self.events_file)
        self.events.writerow(["time", "state", "message"])
        self.telemetry_file = open(os.path.join(self.run_dir, "telemetry.csv"), "w", newline="")
        self.telemetry = csv.writer(self.telemetry_file)
        self.telemetry.writerow(["time", "x", "y", "z", "vx_cmd", "vy_cmd", "min_lidar", "state"])
        self.started = self.clock()

        self.travelled = 0.0
        self.last_position = None
        self.min_lidar = None
        self.plans = []
        self.waypoints = []
        self.mission_start = None
        self.mission_end = None

    def elapsed(self):
        return self.clock() - self.started

    def event(self, state, message):
        self.events.writerow([f"{self.elapsed():.2f}", state, message])
        self.events_file.flush()

    def sample(self, position, command, lidar, state):
        x, y, z = position
        self.telemetry.writerow([f"{self.elapsed():.2f}", f"{x:.3f}", f"{y:.3f}", f"{z:.3f}",
                                 f"{command[0]:.3f}", f"{command[1]:.3f}",
                                 "" if lidar is None else f"{lidar:.3f}", state])

    def update_distance(self, position):
        if self.last_position is not None:
            self.travelled += math.hypot(position[0] - self.last_position[0],
                                         position[1] - self.last_position[1])
        self.last_position = position

    def update_lidar(self, distance):
        if distance is None:
            return
        if self.min_lidar is None or distance < self.min_lidar:
            self.min_lidar = distance

    def add_plan(self, stats):
        self.plans.append(stats)

    def add_waypoint(self, index, target, actual, error):
        self.waypoints.append({
            "index": index,
            "target": [round(target[0], 3), round(target[1], 3)],
            "actual": [round(actual[0], 3), round(actual[1], 3)],
            "error": round(error, 3),
        })

    def summary(self, params, success, reason):
        first_plans = [p for p in self.plans if p.get("reason") == "new_goal"]
        replans = [p for p in self.plans if p.get("reason") == "blocked"]
        duration = None
        if self.mission_start is not None and self.mission_end is not None:
            duration = self.mission_end - self.mission_start
        errors = [w["error"] for w in self.waypoints]
        return {
            "params": params,
            "success": success,
            "finish_reason": reason,
            "planned_length_m": round(sum(p["length"] for p in first_plans), 3),
            "final_planned_length_m": round(self.final_plan_length(), 3),
            "travelled_m": round(self.travelled, 3),
            "plan_time_ms_total": round(sum(p["plan_time_ms"] for p in self.plans), 1),
            "plan_time_ms_mean": round(sum(p["plan_time_ms"] for p in self.plans) / len(self.plans), 1)
            if self.plans else None,
            "expanded_cells_total": sum(p["expanded"] for p in self.plans),
            "expanded_cells_first_plans": sum(p["expanded"] for p in first_plans),
            "replans": len(replans),
            "straight_moves": sum(p["straight"] for p in first_plans),
            "diagonal_moves": sum(p["diagonal"] for p in first_plans),
            "turns": sum(p["turns"] for p in first_plans),
            "mission_time_s": None if duration is None else round(duration, 1),
            "min_lidar_m": None if self.min_lidar is None else round(self.min_lidar, 3),
            "waypoint_errors_m": errors,
            "max_waypoint_error_m": max(errors) if errors else None,
            "mean_waypoint_error_m": round(sum(errors) / len(errors), 3) if errors else None,
            "waypoints": self.waypoints,
            "plans": self.plans,
        }

    def final_plan_length(self):
        last_by_goal = {}
        for p in self.plans:
            last_by_goal[p["goal_index"]] = p["length"]
        return sum(last_by_goal.values())

    def save_summary(self, params, success, reason):
        data = self.summary(params, success, reason)
        with open(os.path.join(self.run_dir, "summary.json"), "w") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
        return data

    def save_map_and_paths(self, map_msg, paths, targets):
        data = {"paths": paths, "targets": [list(t) for t in targets]}
        if map_msg is not None:
            data["map"] = {
                "width": map_msg.info.width,
                "height": map_msg.info.height,
                "resolution": map_msg.info.resolution,
                "origin_x": map_msg.info.origin.position.x,
                "origin_y": map_msg.info.origin.position.y,
                "data": list(map_msg.data),
            }
        with open(os.path.join(self.run_dir, "map_and_paths.json"), "w") as f:
            json.dump(data, f)

    def close(self):
        self.events_file.close()
        self.telemetry_file.close()
