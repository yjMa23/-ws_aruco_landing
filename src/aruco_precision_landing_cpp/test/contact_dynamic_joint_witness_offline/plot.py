#!/usr/bin/env python3
"""Plot verified precontact prediction samples in SI-derived units."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
COLORS = ("#0072B2", "#D55E00", "#009E73", "#CC79A7")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    output = parser.parse_args().output
    plt.rcParams.update({"font.size": 8, "axes.spines.top": False,
                         "axes.spines.right": False, "pdf.fonttype": 42,
                         "svg.hashsalt": "joint-first-touch"})
    fig, panels = plt.subplots(2, 3, figsize=(8.2, 4.4), sharex=True)
    for arm, axes in zip(ARMS, panels):
        result = json.loads((output / f"{arm}.verification.json").read_text())
        rows = result["samples"]
        if not rows:
            axes[0].text(.5, .5, "No verifiable samples", ha="center", transform=axes[0].transAxes)
            continue
        event = result.get("event")
        if event:
            rows = rows + [dict(t_abs_s=event["abs_bracket_s"][0], gap_m=event["gap_left_m"],
                                 velocity_deck_mps=event["foot_velocity_left_deck_mps"])]
        t = np.array([r["t_abs_s"] - 1001. for r in rows])
        gap = np.array([r["gap_m"] for r in rows])
        v = np.array([r["velocity_deck_mps"] for r in rows])
        for ax, data, ylabel in zip(axes, (gap * 1000, v[:, :, 2] * 1000,
                                          np.linalg.norm(v[:, :, :2], axis=2) * 1000),
                                    ("Foot gap (mm)", "Normal speed (mm/s)",
                                     "Tangential speed (mm/s)")):
            for foot, color in enumerate(COLORS):
                ax.plot(t, data[:, foot], color=color, lw=1.05, label=f"Foot {foot}")
            ax.set_ylabel(ylabel)
            ax.axvline(.795, lw=.7, ls=":", color=".45")
            ax.grid(axis="y", alpha=.22)
        axes[0].set_title(f"{arm}  |  {result['outcome'].replace('_', ' ')}", loc="left", fontsize=8)
        axes[0].axhline(0., lw=.7, ls="--", color=".35")
        axes[1].axhline(-50., lw=.7, ls="--", color=".35")
        axes[1].axhline(20., lw=.7, ls="--", color=".35")
        axes[2].axhline(150., lw=.7, ls="--", color=".35")
    for ax in panels[-1]:
        ax.set_xlabel("Time since $T_c$ (s)")
        ax.set_xlim(0., .8)
    handles, labels = panels[0, 0].get_legend_handles_labels()
    if handles:
        fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(.5, .93),
                   ncol=4, frameon=False)
    fig.suptitle("Predicted witness candidate, not plant observation", y=.985, fontsize=10)
    fig.tight_layout(rect=(0., 0., 1., .86))
    for fmt in ("pdf", "svg", "png"):
        metadata = {"CreationDate": None, "ModDate": None} if fmt == "pdf" else (
            {"Date": None} if fmt == "svg" else {})
        with (output / f"joint_first_touch.{fmt}").open("xb") as stream:
            fig.savefig(stream, format=fmt, dpi=300, metadata=metadata)
    plt.close(fig)


if __name__ == "__main__":
    main()
