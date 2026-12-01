"""Draw sealed precontact predictions and the virtual endpoint sign check."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

ARMS = ("CENTER_RELATIVE", "CONTACT_POINT")
COLORS = ("#0072B2", "#D55E00", "#009E73", "#CC79A7")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    directory = parser.parse_args().report
    plt.rcParams.update({"font.size": 8, "axes.spines.top": False, "axes.spines.right": False,
                         "pdf.fonttype": 42, "svg.hashsalt": "signed-crossing"})
    fig, panels = plt.subplots(2, 4, figsize=(11.4, 5.5), sharey="col")
    for i, (arm, axes) in enumerate(zip(ARMS, panels)):
        data = json.loads((directory / f"{arm}.verification.json").read_text())
        event, correction = data.get("event"), data.get("correction", {})
        rows = list(data["samples"])
        if event:
            rows.append(dict(t_abs_s=event["abs_bracket_s"][0], gap_m=event["gap_left_m"],
                             velocity_deck_mps=event["foot_velocity_left_deck_mps"]))
        for j, (ax, label) in enumerate(zip(axes, ("Foot gap (mm)", "Selected gap (µm)",
                                                  "Normal speed (mm/s)", "Tangential speed (mm/s)"))):
            ax.set_title(f"({chr(97+4*i+j)}) {arm}" if j == 0 else f"({chr(97+4*i+j)})", loc="left")
            ax.set_ylabel(label)
            ax.grid(alpha=.20)
            ax.set_xlabel("Time relative to 1001.800 s (ms)" if j == 1 else "Time since $T_c$ (s)")
        if not rows:
            axes[0].text(.5, .5, "No verifiable samples", ha="center", transform=axes[0].transAxes)
            continue
        t = np.array([r["t_abs_s"] - 1001 for r in rows])
        gaps = np.array([r["gap_m"] for r in rows])
        v = np.array([r["velocity_deck_mps"] for r in rows])
        for ax, series, gates in zip(axes[[0, 2, 3]], (gaps, v[:, :, 2], np.linalg.norm(v[:, :, :2], axis=2)),
                                     ((0,), (-50, 20), (150,))):
            ax.set_xlim(0., .8)
            for gate in gates:
                ax.axhline(gate, color=".3", ls="--", lw=.75)
            for foot, color in enumerate(COLORS):
                ax.plot(t, 1000 * series[:, foot], color=color, lw=1.1)
            if event:
                ax.axvline(event["abs_bracket_s"][0] - 1001, color=".25", ls=":", lw=.9)
        zoom = axes[1]
        zoom.set_xlim(-.16, .016)
        zoom.set_ylim(-1.45, .55)
        zoom.axhline(0., color=".3", ls="--", lw=.75)
        if event:
            foot = correction["selected_foot"]
            endpoints = 1000 * (np.array(event["abs_bracket_s"]) - 1001.8)
            zoom.axvspan(*endpoints, color=COLORS[foot], alpha=.3)
            zoom.scatter(endpoints[0], event["gap_left_m"][foot]*1e6, color=COLORS[foot], s=18, zorder=4)
            zoom.scatter(endpoints[1], event["gap_right_m"][foot]*1e6, edgecolors=COLORS[foot],
                         facecolors="white", s=18, zorder=4)
            left_nm = event["gap_left_m"][foot] * 1e9
            right_nm = event["gap_right_m"][foot] * 1e9
            zoom.annotate(f"First-root bracket\n{left_nm:+.2f} / {right_nm:+.2f} nm",
                          xy=(endpoints.mean(), 0), xytext=(-.154, .30),
                          arrowprops=dict(arrowstyle="-", lw=.65), fontsize=7)
        if "recomputed_endpoint_gap_m" in correction:
            zoom.scatter(0., correction["recomputed_endpoint_gap_m"]*1e6, color="black",
                         facecolors="none", s=28, zorder=4)
            zoom.scatter(0., correction["old_endpoint_gap_m"]*1e6, marker="x", color="black", s=23, zorder=4)
    handles = [Line2D([], [], color=color, label=f"Foot {foot}") for foot, color in enumerate(COLORS)]
    handles += [Line2D([], [], marker="o", mfc="white", color=".2", ls="none", label="Virtual continuation"),
                Line2D([], [], marker="x", color=".2", ls="none", label="Prior virtual endpoint"),
                Line2D([], [], color=".3", ls="--", label="Frozen gate")]
    fig.suptitle("Predicted first-touch witness · not plant observation", fontsize=12, y=.99)
    fig.legend(handles=handles, ncol=7, frameon=False, loc="upper center", bbox_to_anchor=(.5, .947))
    fig.tight_layout(rect=(0., 0., 1., .876))
    for extension, metadata in (("pdf", {"CreationDate": None, "ModDate": None}),
                                ("svg", {"Date": None}), ("png", {})):
        with (directory / f"signed_crossing.{extension}").open("xb") as stream:
            fig.savefig(stream, format=extension, metadata=metadata, dpi=300, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    main()
