"""Same-axis scientific rendering of sealed observations."""
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


def draw(reports, out):
    plt.rcParams.update({"font.size": 9, "font.family": "DejaVu Sans", "axes.spines.top": False,
                         "axes.spines.right": False, "svg.hashsalt": "sealed-postcontact",
                         "pdf.fonttype": 42, "svg.fonttype": "none"})
    fig, axs = plt.subplots(4, 2, figsize=(9.1, 8.1), sharex=True, sharey="row")
    colors = ["#0072B2", "#E69F00", "#009E73", "#CC79A7"]
    epoch = 1001.8
    key_colors = ["#252525", "#A64B20", "#777777", "#555555"]
    for col, (arm, rep) in enumerate(reports.items()):
        event = rep["event"]
        xs = rep["samples"]
        t = 1000*(np.array([p["time_abs_s"] for p in xs])-epoch)
        for row in range(4):
            ax = axs[row, col]
            ax.grid(axis="y", color=".91", linewidth=.65)
            for stamp, shade in zip([epoch, rep["first_sample_unloaded_abs_s"],
                                     rep["first_sample_rebound_abs_s"], 1001.9], key_colors):
                ax.axvline(1000*(stamp-epoch), color=shade, lw=.8, ls=":")
        gap_ax, force_ax, rate_ax, thrust_ax = axs[:, col]
        gap_ax.set_title(arm.replace("_", " ").title(), weight="bold")
        gap_ax.axhspan(-2, 2, color=".94", zorder=-2)
        for i, color in enumerate(colors):
            gap_ax.plot(t, [1000*p["gap_m"][i] for p in xs], ".-", ms=2.0, lw=1, color=color)
            gap_ax.plot(1000*(event["time_abs_s"]-epoch), 1000*event["gap_m"][i],
                        marker="D", color=color, ms=3, clip_on=False)
            force_ax.plot(t, [p["fn_model_n"][i] for p in xs], ".-", ms=2, lw=1, color=color)
        force_ax.plot(t, [sum(p["fn_model_n"]) for p in xs], ".-", color="#222222", ms=2., lw=1)
        force_ax.axhline(.02, ls="--", color=".47", lw=.8)
        adop = rep["adoptions"]
        tc = [1000*(p["time_abs_s"]-epoch) for p in adop]+[200.]
        for ax, field in [(rate_ax, 1), (thrust_ax, 0)]:
            adopted = [p["u"][field] for p in adop]
            ax.step(tc, adopted+adopted[-1:], where="post", color="#0072B2", lw=1.1)
            ax.plot(tc[:-1], [p["requested_u"][field] for p in adop], "x", color="#B5542B", ms=5)
        rate_ax.plot(t, [p["omega_frd_radps"][0] for p in xs], ".-", color="#222222", lw=1, ms=2)
        thrust_ax.set_xlabel("Time from first feedback adoption (ms)")
    for ax, label in zip(axs[:, 0], ["Normal gap (mm)", "Model normal force (N)",
                                     "Body roll rate (rad/s)", "Thrust (N)"]):
        ax.set_ylabel(label)
    axs[-1, 0].set_xticks([0, 20, 30, 50, 100, 150, 200],
                         ["0", "", "30", "50", "100", "150", "200"])
    axs[-1, 0].set_xlim(-5, 202)
    handles = [Line2D([], [], color=c, label=f"Foot {i}") for i, c in enumerate(colors)]
    handles += [Line2D([], [], color="#222222", label="Total force / actual rate"),
                Line2D([], [], color="#0072B2", label="Adopted"),
                Line2D([], [], color="#B5542B", marker="x", ls="", label="Requested")]
    fig.legend(handles=handles, loc="upper center", ncol=7, frameon=False, bbox_to_anchor=(.5, .996))
    fig.text(.5, .02, "Diamond: first touch. Vertical lines: feedback (0 ms), unloading (20 ms),\n"
                       "rebound (30 ms), latest quiet start (100 ms). Deadline: 200 ms.",
             ha="center", va="bottom", fontsize=8)
    fig.subplots_adjust(left=.11, right=.98, top=.91, bottom=.115, hspace=.16, wspace=.16)
    for suffix, metadata in [("pdf", {"CreationDate": None, "ModDate": None}),
                             ("svg", {"Date": None}), ("png", {})]:
        fig.savefig(out/f"support_closure.{suffix}", dpi=300, facecolor="white", metadata=metadata)
    plt.close(fig)
