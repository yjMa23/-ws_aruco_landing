"""Render the accepted endpoint metrics and original internal flags from actual JSONL."""
import hashlib
import json
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

from readback import metrics


def main(root):
    output = root / "publication"
    output.mkdir(exist_ok=True)
    path = root / "actual.jsonl"
    raw = path.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    receipt = root / "run.finished.json"
    if not receipt.exists():
        receipt = root / "run.failed.json"
    if json.loads(receipt.read_bytes())["raw_sha256"] != sha:
        raise ValueError("RAW_SHA")
    rows = [json.loads(line) for line in raw.splitlines()]
    adopt = [r for r in rows if r["kind"] == "ADOPT"]
    steps = [r for r in rows if r["kind"] == "STEP" and r["accepted"]]
    if not adopt or not any(r["metrics"] is not None for r in steps):
        return
    half = rows[0]["deck_half_extent_m"]
    display = [(adopt[0]["epoch_s"], adopt[0]["metrics"])] + [
        (r["end_epoch_s"], r["metrics"]) for r in steps if r["metrics"] is not None]
    x = np.array([t - 1.8 for t, _ in display])
    sample = [metrics(m, half) for _, m in display]
    ticks = [r["epoch_s"] - 1.8 for r in adopt]
    flags = [(0., adopt[0]["metrics"]["quiet"])] + [
        (p["epoch_s"] - 1.8, p["quiet"]) for r in steps for p in r["internal"]]
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "svg.fonttype": "none", "savefig.facecolor": "white"})
    fig, axes = plt.subplots(4, 2, figsize=(8.5, 9.0), sharex=True, facecolor="white")
    fields = [
        ("load_n", "Total normal force (N)", .02, 1),
        ("gap_m", "Max. |gap| (m)", .002, 1e-4),
        ("normal_mps", "Max. |normal speed| (m/s)", .01, .001),
        ("tangent_mps", "Max. slip speed (m/s)", .02, .001),
        ("attitude_rad", "Attitude error (rad)", .10, .001),
        ("rate_radps", "Rate error (rad/s)", .20, .001),
        ("footprint_margin_m", "Min. footprint margin (m)", 0., 1.),
    ]
    for k, ax in enumerate(axes.flat):
        for i, t in enumerate(ticks):
            ax.axvline(t, color="#939ca4", linewidth=.8, alpha=.75,
                       label="Command adoption" if i == 0 else None)
        ax.text(0, 1.035, f"({chr(97+k)})", transform=ax.transAxes, va="bottom", fontweight="bold")
        if k < len(fields):
            key, label, gate, lin = fields[k]
            ax.plot(x, [m[key] for m in sample], color="#226286", marker=".", linestyle="none",
                    markersize=4, label="Accepted endpoint")
            ax.axhline(gate, color="#a14322", linewidth=.9, linestyle="--", label="Original gate")
            ax.set_ylabel(label)
            if key not in {"load_n", "footprint_margin_m"}:
                ax.set_yscale("symlog", linthresh=lin)
        else:
            for flag, y, color in ((None, -1, "#666666"), (False, 0, "#a14322"), (True, 1, "#226286")):
                ax.plot([t for t, q in flags if q is flag], [y] * sum(q is flag for _, q in flags),
                        ".", color=color, markersize=3)
            ax.set_yticks([-1, 0, 1], ["Unknown", "Violation", "Quiet"])
            ax.set_ylabel("Original quiet sample")
        ax.set_xlim(-.003, .203)
        ax.grid(axis="y", alpha=.2)
    for ax in axes[-1]:
        ax.set_xlabel("Time since injected contact state (s)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(.5, .949), ncol=3, frameon=False)
    fig.suptitle("Moving support under 50 ms zero-order hold", y=.98, fontsize=11)
    fig.text(.5, .018, f"Raw JSONL SHA-256  {sha}", ha="center", fontsize=7, family="monospace")
    fig.tight_layout(rect=(.015, .04, .99, .906), h_pad=1.45, w_pad=1.4)
    for fmt in ("pdf", "svg", "png"):
        with (output / f"support.{fmt}").open("xb") as f:
            fig.savefig(f, format=fmt, dpi=400)
    plt.close(fig)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
