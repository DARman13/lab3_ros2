#!/usr/bin/env python3
"""Побудова графіків x(t) та v(t) за CSV-файлами delay_sim.

Використання:
  plot_results.py <вихід.png> <файл.csv>[:"підпис"] [<файл.csv>[:"підпис"] ...]
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load(path):
    t, x, v = [], [], []
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t.append(float(row["t"]))
            x.append(float(row["x"]))
            v.append(float(row["v"]))
    return t, x, v


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    out = sys.argv[1]
    series = []
    for arg in sys.argv[2:]:
        path, _, label = arg.partition(":")
        series.append((path, label or path))

    fig, (ax_x, ax_v) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    target = None
    for path, label in series:
        t, x, v = load(path)
        ax_x.plot(t, x, label=label, linewidth=1.6)
        ax_v.plot(t, v, label=label, linewidth=1.6)
        target = target if target is not None else x[-1]

    ax_x.axhline(0.05, color="k", linestyle="--", linewidth=1, label="Ціль 0.05 рад")
    ax_x.set_ylabel("Положення x, рад")
    ax_x.set_title("Перехідний процес П-регулятора приводу суглоба")
    ax_x.grid(True, alpha=0.4)
    ax_x.legend()
    ax_v.set_ylabel("Швидкість v, рад/с")
    ax_v.set_xlabel("Час t, с")
    ax_v.grid(True, alpha=0.4)
    ax_v.legend()
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    print(f"Збережено: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
