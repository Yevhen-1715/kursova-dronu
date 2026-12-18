#!/usr/bin/env python3
import csv
import json
import statistics
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import ScalarFormatter

RESULTS = Path(__file__).resolve().parents[1] / "results"
FIGURES = RESULTS / "figures"
BLUE, ORANGE, GREEN, GREY = "#2a78d6", "#d9622b", "#2c8a57", "#52514e"
COLUMNS = (
    "run", "scenario", "tolerance", "result", "planned_length", "travelled",
    "planning_time_mean_ms", "planning_time_max_ms", "expanded", "replans",
    "straight_moves", "diagonal_moves", "turns", "duration",
    "min_obstacle_distance", "error_mean", "error_max",
)

plt.rcParams.update({
    "font.size": 11, "axes.grid": True, "grid.alpha": 0.3,
    "axes.spines.top": False, "axes.spines.right": False,
})


def load_runs():
    runs = {}
    for file in sorted(RESULTS.glob("t*/summary.json")):
        run = json.loads(file.read_text(encoding="utf-8"))
        errors = run["odometry_errors"] or [float("nan")]
        run.update(
            run=file.parent.name, folder=file.parent,
            error_mean=statistics.mean(errors), error_max=max(errors),
        )
        runs[file.parent.name] = run
    return runs


def save_table(runs):
    with (RESULTS / "table.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, COLUMNS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(runs.values())


def telemetry(run):
    with (run["folder"] / "telemetry.csv").open(encoding="utf-8") as file:
        rows = [row for row in csv.DictReader(file) if row["map_x"]]
    start = next(r for r in rows if r["state"] == "TAKING_OFF")
    for row in rows:
        row["time"] = float(row["t"]) - float(start["t"])
    return [row for row in rows if row["time"] >= 0]


def draw_map(axis, path):
    with np.load(path) as archive:
        data, resolution = archive["data"], float(archive["resolution"])
        x, y = archive["origin"]
    shade = np.where(data < 0, 0.8, np.where(data >= 65, 0.0, 1.0))
    height, width = data.shape
    axis.imshow(
        shade, origin="lower", cmap="gray", vmin=0, vmax=1,
        extent=(x, x + width * resolution, y, y + height * resolution),
    )
    axis.set(xlim=(-1.6, 10.6), ylim=(-1.6, 7.4), xlabel="x, м", ylabel="y, м")
    axis.grid(False)


def draw_points(axis, run):
    axis.plot(*run["start"], "s", color=GREY, ms=7)
    axis.annotate("Старт", run["start"], xytext=(-4, 9), textcoords="offset points",
                  ha="center", color=GREY)
    for i, point in enumerate(run["targets"], 1):
        axis.plot(*point, "o", color=ORANGE, ms=7, zorder=5)
        axis.annotate(f"P{i}", point, xytext=(6, 7), textcoords="offset points",
                      color=ORANGE, weight="bold")


def flight_map(run, name):
    figure, axis = plt.subplots(figsize=(8, 6))
    draw_map(axis, run["folder"] / "map.npz")
    for i, plan in enumerate(run["plans"]):
        axis.plot(*zip(*plan["points"]), "--", color=GREEN, lw=1.6,
                  label="Запланований шлях" if i == 0 else None)
    rows = telemetry(run)
    axis.plot([float(r["x"]) for r in rows], [float(r["y"]) for r in rows],
              color=BLUE, lw=1.8, label="Фактична траєкторія")
    draw_points(axis, run)
    axis.legend(loc="upper right", framealpha=0.95)
    save(figure, name)


def replanning(run, name):
    figure, axes = plt.subplots(1, 2, figsize=(11, 4.3), sharey=True)
    titles = ("а) початковий шлях", "б) шлях після блокування")
    for i, (axis, title) in enumerate(zip(axes, titles)):
        draw_map(axis, run["folder"] / f"plan_{i + 1}.npz")
        points = run["plans"][i]["points"]
        axis.plot(*zip(*points), ".-", color=GREEN, lw=2)
        axis.plot(*points[0], "D", color=BLUE, ms=7)
        draw_points(axis, {**run, "targets": run["targets"][:1]})
        axis.set_title(title)
    save(figure, name)


def speed_profile(run, name):
    rows = telemetry(run)
    time = [row["time"] for row in rows]
    command = [np.hypot(float(r["cmd_x"]), float(r["cmd_y"])) for r in rows]
    figure, (top, bottom) = plt.subplots(2, 1, figsize=(9, 5.6), sharex=True)
    top.plot(time, command, color=ORANGE, lw=1.4, label="Командна")
    top.plot(time, [float(r["speed"]) for r in rows], color=BLUE, lw=1.4,
             label="Фактична")
    top.axhline(run["max_speed"], color=GREY, ls=":", lw=1.2, label="Гранична")
    top.set_ylabel("Швидкість, м/с")
    top.legend(ncol=3, loc="upper right")
    top.set_ylim(0, 1.15)
    bottom.plot(time, [float(r["nearest"] or "nan") for r in rows], color=GREEN)
    bottom.axhline(run["clearance"], color=GREY, ls=":", lw=1.2)
    bottom.annotate("безпечний відступ", (time[-1], run["clearance"]),
                    xytext=(0, 4), textcoords="offset points", ha="right",
                    color=GREY)
    bottom.set(ylabel="До перешкоди, м", xlabel="Час від початку зльоту, с",
               ylim=(0, None))
    save(figure, name)


def tolerance_study(runs):
    series = {}
    for run in runs.values():
        if run["scenario"] == "none" and run["result"] == "FINISHED":
            series.setdefault(run["tolerance"], []).append(run)
    values = sorted(series)
    figure, axes = plt.subplots(1, 3, figsize=(11, 3.8))
    panels = (
        ("error_mean", "Середня похибка точки, м", ".3f"),
        ("duration", "Час місії, с", ".1f"),
        ("travelled", "Пройдена відстань, м", ".2f"),
    )
    for axis, (key, title, digits) in zip(axes, panels):
        means = [statistics.mean(r[key] for r in series[v]) for v in values]
        axis.plot(range(len(values)), means, color=BLUE, lw=2, zorder=2)
        for i, value in enumerate(values):
            axis.plot([i] * len(series[value]), [r[key] for r in series[value]],
                      "o", color=BLUE, alpha=0.5, ms=6)
            axis.annotate(f"{means[i]:{digits}}".replace(".", ","), (i, means[i]),
                          xytext=(0, 10), textcoords="offset points", ha="center")
        axis.set_xticks(range(len(values)),
                        [f"{v:.2f}".replace(".", ",") for v in values])
        axis.set(title=title, xlabel="Допустима помилка, м")
        axis.margins(x=0.15, y=0.25)
    save(figure, "tolerance")


def save(figure, name):
    for axis in figure.axes:
        for scale in (axis.xaxis, axis.yaxis):
            if isinstance(scale.get_major_formatter(), ScalarFormatter):
                scale.set_major_formatter(
                    lambda value, _: f"{value:g}".replace(".", ",")
                )
    figure.tight_layout()
    figure.savefig(FIGURES / f"{name}.png", dpi=200)
    plt.close(figure)


def main():
    FIGURES.mkdir(parents=True, exist_ok=True)
    runs = load_runs()
    if not runs:
        raise SystemExit("Немає результатів: спочатку запустіть experiments.sh")
    save_table(runs)
    for run, name in (("t2_base_1", "map_base"), ("t3_static_1", "map_static"),
                      ("t4_dynamic_1", "map_dynamic")):
        if run in runs:
            flight_map(runs[run], name)
    if "t4_dynamic_1" in runs:
        replanning(runs["t4_dynamic_1"], "replanning")
        speed_profile(runs["t4_dynamic_1"], "speed_dynamic")
    tolerance_study(runs)
    print(f"Оброблено запусків: {len(runs)}; рисунки: {FIGURES}")


if __name__ == "__main__":
    main()
