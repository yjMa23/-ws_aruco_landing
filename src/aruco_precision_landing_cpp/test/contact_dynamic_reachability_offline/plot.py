"""Render the verified same-case measurements and separately archived previews."""
import argparse
from collections import defaultdict
import csv
from datetime import datetime, timezone
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    folder = parser.parse_args().output
    info = json.loads((folder/"diagnosis.json").read_text())
    samples = defaultdict(lambda: defaultdict(list))
    with (folder/"samples.csv").open() as stream:
        for r in csv.DictReader(stream):
            samples[r["arm"]][float(r["time_abs_s"])].append(r)

    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9,
                         "svg.hashsalt": "dynamic-first-touch-seed0", "pdf.fonttype": 42})
    fig, axes = plt.subplots(2, 2, figsize=(8.5, 5.8), layout="constrained")
    tc, deadline = info["tc_abs_s"], info["deadline_abs_s"]
    labels = ("A  Center-relative", "B  Contact-point")
    styles = (("#0072B2", "-", "o"), ("#D55E00", "--", "s"))
    gap, normal, tangent, preview = axes.flat
    for panel, title in zip(axes.flat, ("(a)  Model gap envelope",
                                         "(b)  Model mean foot normal speed",
                                         "(c)  Model maximum foot tangential speed",
                                         "(d)  Minimum terminal gap at Tc")):
        panel.set_title(title, loc="left")
        panel.grid(alpha=.25, linewidth=.6)
        panel.spines[["right", "top"]].set_visible(False)
    for (arm, summary), label, (color, ls, marker) in zip(info["arms"].items(), labels, styles):
        arm_samples = samples[arm]
        for panel, key, reducer in ((gap, "gap_m", min), (normal, "vn_mps", lambda v: sum(v)/4),
                                    (tangent, "vt_mps", max)):
            times = sorted(t for t in arm_samples if t >= tc)
            values = [reducer([float(r[key]) for r in arm_samples[t]]) for t in times]
            panel.plot([t-tc for t in times], values, color=color, linestyle=ls, lw=1.45,
                       label=label)
        estimates = [min(p["gap_m"]) for p in summary["previews"]]
        x = [-.075, .075] if arm == "CENTER_RELATIVE" else [.075, -.075]
        preview.plot([x[0], 1+x[0]], estimates, ls="none", marker=marker, color=color,
                     mfc="white", mew=1.3)
        preview.plot([2+x[0]], [summary["budget"]["entry_gap_m"]], ls="none",
                     marker=marker, color=color, mew=1.3)
    for panel in (gap, normal, tangent):
        panel.axvline(0, color=".30", ls=":", lw=.9)
        panel.axvline(deadline-tc, color=".30", ls="-.", lw=.9)
        panel.set_xlim(-.025, 1.035)
        panel.set_xticks((0, .25, .5, .75, 1), ("Tc", "0.25", "0.50", "0.75", "Deadline"))
        panel.set_xlabel("Time from Tc [s]")
    gap.axhline(0, color=".45", lw=.6)
    normal.axhline(0, color=".45", lw=.6)
    tangent.axhline(.15, color=".45", lw=.8)
    tangent.text(.06, .153, "Terminal gate reference", color=".3", fontsize=8)
    gap.set_ylabel("Gap [m]")
    gap.set_ylim(-.00015, .0047)
    normal.set_ylabel("Normal speed [m/s]")
    tangent.set_ylabel("Tangential speed [m/s]")
    preview.set_ylabel("Gap [m]")
    preview.set_xticks((0, 1, 2), ("1000.00 s\nPreview", "1000.05 s\nPreview", "1001.00 s\nModel"))
    preview.set_xlim(-.35, 2.35)
    gap.legend(loc="lower left", frameon=False)
    fig.suptitle("Heave and roll, seed 0  |  Tc = 1001 s  |  Deadline = 1002 s")

    for ext, metadata in (("svg", {"Date": "2026-12-01"}),
                          ("pdf", {"CreationDate": datetime(2026, 12, 1, tzinfo=timezone.utc)}),
                          ("png", {})):
        with (folder/f"first_touch_budget.{ext}").open("xb") as stream:
            fig.savefig(stream, format=ext, dpi=300, facecolor="white", metadata=metadata)
    plt.close(fig)


if __name__ == "__main__":
    main()
