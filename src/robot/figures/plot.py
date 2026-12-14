"""Vẽ bản đồ pha TN B từ results/phase.csv bằng Matplotlib."""

import csv
from collections import Counter
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator


def main():
    folder = Path(__file__).resolve().parent
    with (folder.parent / "results" / "phase.csv").open(encoding="utf-8", newline="") as file:
        tuning = [row for row in csv.DictReader(file) if row["split"] == "tuning"]

    counts = Counter()
    total = Counter()
    for row in tuning:
        cell = row["path_source"], float(row["width"]), float(row["lookahead"])
        counts[cell] += int(row["success"])
        total[cell] += 1

    widths = sorted({width for _, width, _ in total})
    lookaheads = sorted({lookahead for _, _, lookahead in total})
    names = {"centerline": "Tâm hành lang", "astar": "Đường A*"}
    sources = [source for source in names if any(key[0] == source for key in total)]
    n_seeds = max(total.values())
    speed = float(tuning[0]["v_ref"])

    fig, axes = plt.subplots(1, len(sources), figsize=(5 * len(sources) + 1, 4.3),
                             sharey=True, squeeze=False, layout="constrained")
    for ax, source in zip(axes[0], sources):
        grid = [[counts[source, w, ld] for ld in lookaheads] for w in widths]
        image = ax.imshow(grid, origin="lower", aspect="auto", cmap="Blues", vmin=0, vmax=n_seeds)
        ax.set_title(names[source])
        ax.set_xticks(range(len(lookaheads)), [f"{ld:g}" for ld in lookaheads])
        ax.set_yticks(range(len(widths)), [f"{w:g}" for w in widths])
        ax.set_xlabel("Khoảng nhìn trước (m)")
        for y, row in enumerate(grid):
            for x, count in enumerate(row):
                ax.text(x, y, str(count), ha="center", va="center",
                        color="white" if count > 0.6 * n_seeds else "#102c46")

    axes[0, 0].set_ylabel("Bề rộng hành lang (m)")
    bar = fig.colorbar(image, ax=axes.ravel().tolist(), shrink=0.85)
    bar.set_label(f"Số lượt tới đích trên {n_seeds} seed tuning")
    bar.locator = MaxNLocator(integer=True)
    bar.update_ticks()
    fig.suptitle(f"TN B · Tỉ lệ tới đích ở tốc độ đặt {speed:g} m/s")
    fig.savefig(folder / "phase_success.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
