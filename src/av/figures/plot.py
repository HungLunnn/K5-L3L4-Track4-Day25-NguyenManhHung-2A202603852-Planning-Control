"""Vẽ biểu đồ TN A từ CSV. Chạy bằng Python có cài matplotlib."""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    folder = Path(__file__).resolve().parent
    with (folder.parent / "results" / "delay_sweep.csv").open(encoding="utf-8", newline="") as file:
        rows = list(csv.DictReader(file))

    styles = (
        ("pure_pursuit", False, "Pure pursuit", "#17607d"),
        ("stanley", False, "Stanley", "#b54b30"),
        ("mpc", False, "MPC", "#6e589f"),
        ("mpc", True, "MPC bù trễ", "#28745b"),
    )
    speeds = sorted({float(row["v_set"]) for row in rows})
    fig, axes = plt.subplots(1, len(speeds), figsize=(10, 4), sharey=True)
    handles = {}
    for ax, speed in zip(axes, speeds):
        for kind, compensate, label, color in styles:
            series = [row for row in rows if row["kind"] == kind and float(row["v_set"]) == speed
                      and bool(float(row.get("comp_delay") or 0)) == compensate]
            if compensate:
                series.extend(row for row in rows if row["kind"] == "mpc" and float(row["v_set"]) == speed
                              and float(row["delay"]) == 0.0)
            if not series:
                continue
            series.sort(key=lambda row: float(row["delay"]))
            delays = [float(row["delay"]) for row in series]
            errors = [float(row["cte_rms"]) for row in series]
            line, = ax.plot(delays, errors, marker="o", markersize=4, color=color, label=label,
                            linestyle="--" if compensate else "-")
            handles[label] = line
            for row, delay, error in zip(series, delays, errors):
                if row["completed"] == "0":
                    ax.scatter(delay, error, color=color, marker="x", s=85, linewidths=2, zorder=4)
        ax.set_title(f"{speed:g} m/s")
        ax.set_xlabel("Trễ actuator (s)")
        ax.set_xticks(sorted({float(row["delay"]) for row in rows}))
        ax.grid(axis="y", alpha=0.25)
        ax.set_yscale("log")
    axes[0].set_ylabel("CTE rms (m, thang log)")
    fig.suptitle("TN A · Sai số bám làn theo trễ actuator trên đường trống", fontsize=13)
    fig.legend(handles.values(), handles.keys(), loc="lower center", ncol=len(handles), frameon=False)
    fig.text(0.5, 0.105, "Dấu × đánh dấu lượt chưa hoàn thành. Tốc độ trong tiêu đề là tốc độ đặt.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=(0, 0.15, 1, 0.92))
    fig.savefig(folder / "delay_cte.png", dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    main()
