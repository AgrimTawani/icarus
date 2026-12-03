#!/usr/bin/env python3
"""Draw decision-speed.png. The numbers come from docs/research."""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.family": ["Helvetica", "Arial", "Liberation Sans", "DejaVu Sans"], "font.size": 12})
figure, axes = plt.subplots(1, 2, figsize=(10, 2.7), facecolor="white")
for axis, title, values in ((axes[0], "Median time per decision", (14.9, 2)), (axes[1], "Model time, same five requests", (346, 65))):
    axis.barh(["Before", "After"], values, color=["#94A3B8", "#2563EB"], height=0.55)
    axis.invert_yaxis()
    axis.set_xlim(0, max(values) * 1.2)
    axis.set_title(title, loc="left", fontweight="bold", fontsize=13, color="#1E293B", pad=12)
    axis.set_xticks([])
    axis.tick_params(left=False, labelsize=12)
    axis.spines[:].set_visible(False)
    for row, value in enumerate(values):
        about = "about " if value == 2 else ""
        axis.text(value + max(values) * 0.02, row, f"{about}{value:g} s", va="center", fontweight="bold", color="#1E293B")
figure.tight_layout(w_pad=4)
figure.savefig(Path(__file__).with_name("decision-speed.png"), dpi=160)
