#!/usr/bin/env python3
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot_run(run_dir):
    with open(os.path.join(run_dir, "map_and_paths.json")) as f:
        data = json.load(f)
    xs, ys = [], []
    with open(os.path.join(run_dir, "telemetry.csv")) as f:
        for row in csv.DictReader(f):
            xs.append(float(row["x"]))
            ys.append(float(row["y"]))

    plt.figure(figsize=(9, 7))
    if "map" in data:
        m = data["map"]
        grid = np.array(m["data"]).reshape(m["height"], m["width"])
        image = np.where(grid < 0, 0.75, np.where(grid >= 65, 0.0, 1.0))
        extent = [m["origin_x"], m["origin_x"] + m["width"] * m["resolution"],
                  m["origin_y"], m["origin_y"] + m["height"] * m["resolution"]]
        plt.imshow(image, origin="lower", cmap="gray", vmin=0, vmax=1, extent=extent)

    first = {}
    for p in data["paths"]:
        first.setdefault(p["goal_index"], p)
    for i, p in enumerate(data["paths"]):
        pts = np.array(p["points"])
        is_first = first[p["goal_index"]] is p
        plt.plot(pts[:, 0], pts[:, 1], "b--" if is_first else "m--", linewidth=1.2,
                 label=("Запланований шлях" if is_first else "Перебудований шлях")
                 if i == 0 or not is_first else None)

    plt.plot(xs, ys, "r-", linewidth=1.5, label="Фактична траєкторія")
    for i, t in enumerate(data["targets"]):
        plt.plot(t[0], t[1], "go", markersize=8)
        plt.text(t[0] + 0.15, t[1] + 0.15, f"P{i + 1}", color="g", fontsize=11)
    if xs:
        plt.plot(xs[0], ys[0], "k^", markersize=9, label="Старт")
    plt.xlabel("x, м")
    plt.ylabel("y, м")
    handles, labels = plt.gca().get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    plt.legend(unique.values(), unique.keys(), loc="upper right")
    plt.axis("equal")
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    out = os.path.join(run_dir, "map_route.png")
    plt.savefig(out, dpi=150)
    print(out)


if __name__ == "__main__":
    for run in sys.argv[1:]:
        plot_run(run)
