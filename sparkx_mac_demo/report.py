"""Draw one mission as a single PNG: truth vs what the team believed, plus the score sheet.

Left: the team's occupancy map with the true walls outlined, the path the rover drove (ground truth),
true survivors, mannequins, heat decoys, fires and markers, and what the team reported.
Right: the score breakdown and the first events of the run.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from team.planner import N, ORIGIN, RES  # noqa: E402


def draw_run(out_dir, summary):
    data = np.load(os.path.join(out_dir, "map.npz"))
    l = data["logodds"]
    ext = (ORIGIN, ORIGIN + N * RES, ORIGIN, ORIGIN + N * RES)
    img = np.full(l.shape, 0.5)
    img[l < -0.2] = 1.0                     # known free: white
    img[l > 0.5] = 0.0                      # occupied: black
    img = img.T                             # imshow rows are y

    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(15, 8), gridspec_kw={"width_ratios": [1.5, 1]})
    ax.imshow(img, cmap="gray", origin="lower", extent=ext, vmin=0, vmax=1, alpha=0.9)
    for x0, y0, x1, y1 in data["rects"]:     # true solid geometry, for comparison only
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="tab:red", lw=0.8, ls="--"))

    path = data["truth_path"]
    ax.plot(path[:, 1], path[:, 2], color="tab:blue", lw=1.2, label="rover path (truth)")
    for s in data["survivors"]:
        rescued = bool(s[2])
        ax.scatter(s[0], s[1], s=180, marker="o" if rescued else "o",
                   facecolors="tab:green" if rescued else "none", edgecolors="tab:green", linewidths=2,
                   zorder=5, label=None)
    for m in data["mannequins"]:
        ax.scatter(m[0], m[1], s=90, marker="x", color="tab:gray", zorder=5)
    for d in data["decoys"]:
        ax.scatter(d[0], d[1], s=90, marker="s", color="tab:orange", zorder=5)
    for fx, fy, fr in data["fires"]:
        ax.add_patch(plt.Circle((fx, fy), fr, color="tab:red", alpha=0.25, zorder=2))
    for mid, mx, my in data["markers"]:
        ax.scatter(mx, my, s=40, marker="^", color="tab:purple", zorder=5)
        ax.text(mx + 0.6, my + 0.6, str(int(mid)), color="tab:purple", fontsize=8, zorder=6)
    for r in summary["survivor_candidates"]:
        if r["status"] == "RESCUED":
            ax.scatter(r["x"], r["y"], s=60, marker="*", color="gold", edgecolors="black", zorder=7)
        elif r["n"] >= 2:
            ax.scatter(r["x"], r["y"], s=60, marker="P", color="tab:cyan", edgecolors="black", zorder=6)
    ax.add_patch(plt.Circle((0, 0), 3.0, fill=False, ls=":", color="black"))
    ax.set_xlim(-30, 30)
    ax.set_ylim(-30, 30)
    ax.set_aspect("equal")
    ax.set_title(f"{summary['run']}: team map (white free, black wall), truth path and entities", fontsize=10)
    handles = [plt.Line2D([], [], color="tab:blue", label="rover path (truth)"),
               plt.Line2D([], [], marker="o", ls="", mfc="none", mec="tab:green", label="survivor (open = not rescued)"),
               plt.Line2D([], [], marker="o", ls="", color="tab:green", label="survivor (filled = rescued)"),
               plt.Line2D([], [], marker="*", ls="", color="gold", mec="black", label="team: rescued"),
               plt.Line2D([], [], marker="P", ls="", color="tab:cyan", mec="black", label="team: candidate"),
               plt.Line2D([], [], marker="x", ls="", color="tab:gray", label="mannequin (cold)"),
               plt.Line2D([], [], marker="s", ls="", color="tab:orange", label="heat decoy"),
               plt.Line2D([], [], marker="^", ls="", color="tab:purple", label="marker (id)"),
               plt.Rectangle((0, 0), 1, 1, color="tab:red", alpha=0.25, label="fire hazard")]
    ax.legend(handles=handles, loc="lower left", fontsize=7, framealpha=0.9)

    sc = summary["score"]
    lines = [
        f"Run {summary['run']}   model: {summary['model']}",
        f"Finish: {sc['finish_reason']}   sim time {sc['mission_time_s']} s",
        "",
        f"Rescued: {len(sc['rescued'])} / {sc['survivors_total']}  {sc['rescued']}",
        f"Rejected reports: {sc['rejected_reports']}",
        f"Late reports: {sc['late_reports']}",
        "",
        f"Events (rescue, penalties, bonuses): {sc['collision_and_rescue_events']:+.1f}",
        f"Clue bonus: {sc['clue_bonus']:+.0f}",
        f"Late penalty: {sc['late_penalty']:+.0f}",
        f"Map score (demo approximation): {sc['map_score']}   {sc['map_detail']}",
        f"Semantic score (demo approximation): {sc['semantic_score']}   {sc['semantic_detail']}",
        "",
        f"TOTAL: {sc['total']}",
        "",
        "Clues:",
    ]
    lines += [f"  {c['hint']} -> {c['survivor']}: {c['text']}" for c in summary["clues"]]
    lines += [f"  status {k}: {v}" for k, v in summary["clue_status"].items()]
    lines += ["", "Survivor records (team):"]
    lines += [f"  {r['id']} n={r['n']} {r['status']} at ({r['x']:.1f},{r['y']:.1f})" for r in summary["survivor_candidates"][:8]]
    ax2.axis("off")
    ax2.text(0.0, 1.0, "\n".join(lines), va="top", family="monospace", fontsize=8.5)
    fig.tight_layout()
    out = os.path.join(out_dir, "mission.png")
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return out
