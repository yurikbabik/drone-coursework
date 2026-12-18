#!/usr/bin/env python3
"""Т5: таблиця і графік впливу допустимої помилки точки — числа лише з журналів польотів.

Використання: python3 scripts/t5_report.py out.png log/runs/T5_tol010 log/runs/T5_tol020 log/runs/T5_tol040
Друкує таблицю Markdown і зберігає графік (малі кратні: одна вісь на панель).
"""
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# Палітра — та сама, що в plot_flight.py: категорійні кольори в сталому порядку.
SERIES = ["#257de0", "#f47230", "#00b894"]
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"


def load(run):
    s = json.loads((Path(run) / "summary.json").read_text(encoding="utf-8"))
    s["tol"] = float(s["study_value"])
    s["errors"] = [s["waypoint_errors_m"][str(i)] for i in range(len(s["waypoint_errors_m"]))]
    with open(Path(run) / "events.csv", encoding="utf-8") as f:
        s["plans"] = sum(json.loads(r["data"])["type"] == "plan" for r in csv.DictReader(f))
    return s


def md(head, rows):
    out = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    return "\n".join(out + ["| " + " | ".join(r).replace(".", ",") + " |" for r in rows])


def table(runs):
    """Показники розділів 9–10 методички (табл. 7), усі з summary.json і events.csv."""
    plan = md(["Допуск, м", "Довжина запланованого шляху, м", "Час планування (усі плани), мс",
               "Макс. час одного плану, мс", "Планів", "Розгорнуті клітини (початкові плани)",
               "Розгорнуті клітини (усі плани)", "Гориз./верт. переходи", "Діагональні переходи", "Повороти"],
              [[f"{s['tol']:.2f}", f"{s['planned_length_m']:.2f}", f"{s['plan_time_ms_total']:.0f}",
                f"{s['plan_time_ms_max']:.0f}", str(s["plans"]), str(s["expanded_cells"]),
                str(s["expanded_cells_all_plans"]), str(s["straight_moves"]), str(s["diagonal_moves"]),
                str(s["turns"])] for s in runs])
    flight = md(["Допуск, м", "P1", "P2", "P3", "P4", "P5", "Макс. похибка, м", "Сер. похибка, м",
                 "Пройдено, м", "Час місії, с", "Перебудов", "Мін. відстань (LiDAR), м",
                 "Макс. розбіжність SLAM, м", "Результат", "Успішність"],
                [[f"{s['tol']:.2f}", *[f"{x:.3f}" for x in s["errors"]], f"{max(s['errors']):.3f}",
                  f"{sum(s['errors']) / len(s['errors']):.3f}", f"{s['travelled_m']:.2f}",
                  f"{s['mission_time_s']:.1f}", str(s["replans"]), f"{s['min_distance_m']:.3f}",
                  f"{s['max_slam_drift_m']:.3f}", s["result"], "так" if s["success"] else "ні"] for s in runs])
    return "Маршрут і планування (початкові плани — перший план до кожної з 5 точок):\n\n" + plan + \
        "\n\nПоліт:\n\n" + flight


def style(ax, title, ylabel):
    ax.set_title(title, loc="left", fontsize=10, color=TEXT)
    ax.set_ylabel(ylabel, color=TEXT2, fontsize=9)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#cccccc")
    ax.tick_params(colors=TEXT2, labelsize=8)


def bars(ax, runs, key, fmt):
    """Одна величина на допуск: стовпчик кольору допуску, значення над ним."""
    labels = [f"{s['tol']:.2f} м".replace(".", ",") for s in runs]
    values = [s[key] for s in runs]
    rects = ax.bar(labels, values, width=0.55, color=SERIES[:len(runs)], edgecolor="white", linewidth=2)
    for r, v in zip(rects, values):
        ax.annotate(fmt.format(v).replace(".", ","), (r.get_x() + r.get_width() / 2, v),
                    textcoords="offset points", xytext=(0, 3), ha="center", fontsize=8, color=TEXT)
    ax.set_ylim(0, max(values) * 1.18)
    ax.set_xlabel("допустима помилка точки", color=TEXT2, fontsize=9)


def main(out_png, *run_dirs):
    runs = sorted((load(r) for r in run_dirs), key=lambda s: s["tol"])
    print(table(runs))

    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2), dpi=150, gridspec_kw={"width_ratios": [2.2, 1, 1]})
    ax = axes[0]
    width = 0.8 / len(runs)
    n = len(runs[0]["errors"])
    for k, s in enumerate(runs):
        xs = [i + (k - (len(runs) - 1) / 2) * width for i in range(n)]
        ax.bar(xs, s["errors"], width=width, color=SERIES[k], edgecolor="white", linewidth=2,
               label=f"допуск {s['tol']:.2f} м".replace(".", ","))
        ax.axhline(s["tol"], color=SERIES[k], lw=1, ls=(0, (4, 3)))  # межа допуску тим самим кольором
    ax.set_xticks(range(n), [f"P{i + 1}" for i in range(n)])
    ax.set_ylim(0, max(s["tol"] for s in runs) * 1.12)
    style(ax, "Похибка в контрольних точках (за /odometry); пунктир — допуск", "похибка, м")
    ax.legend(fontsize=8, frameon=False, loc="upper left", ncol=3)

    bars(axes[1], runs, "mission_time_s", "{:.1f}")
    style(axes[1], "Час місії", "с (час симуляції)")
    bars(axes[2], runs, "travelled_m", "{:.1f}")
    style(axes[2], "Пройдена відстань", "м")

    fig.suptitle("Т5: вплив допустимої помилки точки, маршрут R04_v32 без перешкод "
                 "(однакові початкові умови)", x=0.01, ha="left", fontsize=11, color=TEXT)
    fig.tight_layout()
    fig.savefig(out_png)
    print(f"збережено: {out_png}")


if __name__ == "__main__":
    main(*sys.argv[1:])
