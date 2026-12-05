#!/usr/bin/env python3
import csv
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLUMNS = [
    ("safety_margin", "Відступ, м"),
    ("planned_length_m", "Довжина плану, м"),
    ("final_planned_length_m", "Довжина фін. плану, м"),
    ("travelled_m", "Пройдено, м"),
    ("plan_time_ms_total", "Час планування, мс"),
    ("expanded_cells_first_plans", "Розгорнуті клітини"),
    ("replans", "Перебудови"),
    ("straight_moves", "Гориз./верт. переходи"),
    ("diagonal_moves", "Діагональні переходи"),
    ("turns", "Повороти"),
    ("mission_time_s", "Час місії, с"),
    ("min_lidar_m", "Мін. відстань, м"),
    ("mean_waypoint_error_m", "Сер. похибка, м"),
    ("max_waypoint_error_m", "Макс. похибка, м"),
    ("success", "Успіх"),
]


def load(run_dir):
    with open(os.path.join(run_dir, "summary.json")) as f:
        data = json.load(f)
    data["safety_margin"] = data["params"]["safety_margin"]
    return data


def main(out_dir, runs):
    rows = sorted((load(r) for r in runs), key=lambda d: d["safety_margin"])
    os.makedirs(out_dir, exist_ok=True)

    with open(os.path.join(out_dir, "comparison.csv"), "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([title for _, title in COLUMNS])
        for r in rows:
            writer.writerow([r[key] for key, _ in COLUMNS])

    for key, title in COLUMNS:
        print(f"{title:28s}" + "".join(f"{str(r[key]):>12s}" for r in rows))

    margins = [r["safety_margin"] for r in rows]
    fig, axes = plt.subplots(2, 2, figsize=(10, 8))
    plots = [
        ("planned_length_m", "Довжина запланованого шляху, м"),
        ("min_lidar_m", "Мінімальна відстань до перешкод, м"),
        ("expanded_cells_first_plans", "Кількість розгорнутих клітин"),
        ("mission_time_s", "Тривалість місії, с"),
    ]
    for ax, (key, title) in zip(axes.flatten(), plots):
        ax.plot(margins, [r[key] for r in rows], "o-", linewidth=2)
        ax.set_title(title)
        ax.set_xlabel("Безпечний відступ, м")
        ax.set_xticks(margins)
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "safety_margin.png"), dpi=150)
    print(os.path.join(out_dir, "safety_margin.png"))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:])
