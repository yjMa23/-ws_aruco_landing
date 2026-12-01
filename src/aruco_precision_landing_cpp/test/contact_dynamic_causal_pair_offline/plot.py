"""Publication figure from sealed model samples and frozen numerical predictions."""
import os
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from experiment import ARMS, SIGNED, load, rows


def plot(out, report):
    os.environ["SOURCE_DATE_EPOCH"] = "1796083200"
    matplotlib.rcParams.update({"font.size": 9, "axes.spines.top": False,
                               "axes.spines.right": False, "svg.hashsalt": "causal-pair"})
    results = load(report / "comparison.json")
    fig, axes = plt.subplots(4, 2, figsize=(8.2, 7.4), sharex=True, sharey="row",
                             constrained_layout=True, facecolor="white")
    colors = ["#1a5276", "#b03a2e", "#117864", "#6c3483"]
    for col, arm in enumerate(ARMS):
        data = rows(out / f"{arm}.jsonl")
        model = [(r["time_abs_s"], r["metrics"]) for r in data if r["kind"] == "START"]
        model += [(r["end_abs_s"], r["metrics"]) for r in data if r["kind"] == "STEP"]
        if not model:
            continue
        pred = load(SIGNED / "readback" / f"{arm}.verification.json")
        pred_samples = pred["samples"]
        root = results[arm]["predicted_root_abs_s"]
        root_time = sum(root)/2 - 1001
        for i, color in enumerate(colors):
            axes[0, col].plot([t-1001 for t, _ in model], [m["gap_m"][i] for _, m in model],
                              color=color, lw=1.1, label=f"Foot {i}")
            axes[0, col].plot([s["t_abs_s"]-1001 for s in pred_samples],
                              [s["gap_m"][i] for s in pred_samples], "--", color=color,
                              lw=.75, alpha=.65, zorder=1)
            for row, key in [(1, "fn_model_n"), (2, "vt_mps")]:
                axes[row, col].plot([t-1001 for t, _ in model], [m[key][i] for _, m in model],
                                    color=color, lw=1.0)
        adopts = [r for r in data if r["kind"] == "ADOPT"]
        if adopts:
            xs = [r["time_abs_s"]-1001 for r in adopts] + [results[arm]["end_abs_s"]-1001]
            us = [r["u"][0] for r in adopts]
            axes[3, col].step(xs, us + us[-1:], where="post", color="#242424", lw=1)
        actual = results[arm]["actual_event"]
        stop = results[arm]["end_abs_s"]-1001
        for ax in axes[:, col]:
            ax.set_facecolor("white")
            ax.grid(axis="y", color="#e9e9e9", lw=.6)
            ax.axvline(1, color="#808080", lw=.7)
            ax.axvline(root_time, color="#9c6114", ls="--", lw=1.)
            if actual:
                ax.axvline(actual["time_abs_s"]-1001, color="black", lw=1.)
            if stop < 1:
                ax.axvspan(stop, 1, color="#888888", alpha=.10, linewidth=0)
            ax.set_xlim(0, 1.01)
        axes[0, col].axhline(0, color="#808080", lw=.6)
        axes[0, col].set_title(f"{'A' if col == 0 else 'B'}   {arm.replace('_', ' ').title()}",
                               loc="left", fontweight="bold")
        reason = results[arm]["reason"]
        annotation = {
            "UNRESOLVED_FIRST_CONTACT_INTERVAL": "Stopped: unresolved first-contact interval",
            "FIXED_SEQUENCE_EXHAUSTED_NO_CONTACT": "Stopped: fixed sequence exhausted",
            "ORIGINAL_DEADLINE": "Original deadline",
        }.get(reason, f"Stopped: {reason.replace('_', ' ').lower()}")
        axes[3, col].set_xlabel("Time since handoff (s)\n" + annotation)
    for ax, title in zip(axes[:, 0], ("Foot gap (m)", "Model normal force (N)",
                                     "Tangential speed (m/s)", "Adopted thrust (N)")):
        ax.set_ylabel(title)
    axes[0, 0].legend(ncol=2, fontsize=7, frameon=False)
    fig.suptitle("Fixed-command adoption in the synthetic contact proxy\n"
                 "Solid curves: model observations   |   Dashed: numerical predictions   |   "
                 "Gray shading: unobserved")
    for suffix in ("pdf", "svg", "png"):
        path = report / f"causal_pair.{suffix}"
        with path.open("xb") as stream:
            fig.savefig(stream, format=suffix, dpi=300, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    plot(*map(Path, sys.argv[1:]))
