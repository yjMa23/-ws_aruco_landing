"""Matched event-bracket and postcontact panels from the sealed pair."""
import os
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

from experiment import ARMS, load, rows

out, report = map(Path, sys.argv[1:])
os.environ["SOURCE_DATE_EPOCH"] = "1796083200"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                     "svg.hashsalt": "causal-pair-detail"})
results = load(report/"comparison.json")
fig, (root, load_ax, gap_ax) = plt.subplots(3, 1, figsize=(7.1, 6.0),
                                          constrained_layout=True, facecolor="white")
colors = ("#007298", "#ac4422")
labels = ("A — Center relative", "B — Contact point")
t0 = results[ARMS[0]]["predicted_root_abs_s"][0]
for i, (arm, label, color) in enumerate(zip(ARMS, labels, colors)):
    result = results[arm]
    event = result["actual_event"]
    low, high = [(t-t0)*1e6 for t in result["predicted_root_abs_s"]]
    root.plot([low, high], [i,i], lw=2, ls="--", color="#9c6114")
    root.plot([(event["time_abs_s"]-t0)*1e6], [i], "o", color=color,
              markeredgecolor="white", markeredgewidth=.6, ms=7)
    trace = [r for r in rows(out/f"{arm}.jsonl")
             if r["kind"] == "STEP" and r["end_abs_s"] >= event["time_abs_s"]]
    t = [r["end_abs_s"]-1001 for r in trace]
    style = "-" if i == 0 else (0, (4, 1.5))
    load_ax.plot(t, [sum(r["metrics"]["fn_model_n"]) for r in trace], color=color,
                 label=label, ls=style, lw=1.4)
    gap_ax.plot(t, [min(r["metrics"]["gap_m"]) for r in trace], color=color, ls=style, lw=1.4)
root.set(yticks=[0, 1], yticklabels=labels, ylim=(1.5, -.5),
         xlabel="Time since lower prediction bound (µs)", title="First-contact event")
root.legend(handles=[Line2D([], [], color="#9c6114", ls="--", label="Predicted root interval"),
                     Line2D([], [], color="black", marker="o", ls="none", label="Model event")],
            loc="upper right", fontsize=8, frameon=False)
for ax in (load_ax, gap_ax):
    ax.set_xlim(.795, 1.005)
    ax.grid(axis="y", color="#e9e9e9", lw=.6)
    for x, col in ((.8, "#8c8c8c"), (.83, "#535353"), (1., "#8c8c8c")):
        ax.axvline(x, color=col, lw=.7, linestyle=":")
load_ax.set(ylabel="Total model normal force (N)", title="Contact support after the first event")
load_ax.legend(frameon=False, fontsize=8)
gap_ax.axhline(0, color="#808080", lw=.6)
gap_ax.set(ylabel="Minimum foot gap (m)", xlabel="Time since handoff (s)")
gap_ax.annotate("First sampled rebound", xy=(.83, .0003), xytext=(.845, .0015),
                arrowprops={"arrowstyle": "->", "linewidth": .7}, fontsize=8)
for suffix in ("pdf", "svg", "png"):
    with (report/f"causal_pair_detail.{suffix}").open("xb") as stream:
        fig.savefig(stream, format=suffix, dpi=300, facecolor="white")
plt.close(fig)
