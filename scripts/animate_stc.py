"""Generate side-by-side STC-DFS vs STC-Opt coverage animations from real C++ paths.

Reads `results/stc_demo_paths.json` produced by `bench_stc` and renders GIF
(and MP4 when ffmpeg is available) into `results/figures/`.

Usage:
    python scripts/animate_stc.py [results_dir] [--presenter "Đinh Hoàng Duy Khánh"]
"""
import argparse
import json
import os
import shutil
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter
from matplotlib.patches import Patch
import numpy as np


def cumulative_turns(path):
    """Compute cumulative 90-degree direction changes at each step index."""
    n = len(path)
    cum = np.zeros(n, dtype=int)
    if n < 2:
        return cum
    prev_dir = None
    turns = 0
    for i in range(1, n):
        dr = int(path[i][0] - path[i - 1][0])
        dc = int(path[i][1] - path[i - 1][1])
        cur_dir = (dr, dc)
        if prev_dir is not None and cur_dir != prev_dir:
            turns += 1
        cum[i] = turns
        prev_dir = cur_dir
    return cum


def make_base_rgb(grid):
    """Build static RGB background: dark obstacles, amber omitted partial cells, pale free cells."""
    rows, cols = grid.shape
    rgb = np.ones((rows, cols, 3), dtype=float) * 0.965
    rgb[grid == 1] = [0.14, 0.19, 0.27]  # Obstacle: dark slate

    for mr in range(rows // 2):
        for mc in range(cols // 2):
            blk = grid[2 * mr:2 * mr + 2, 2 * mc:2 * mc + 2]
            s = int(blk.sum())
            if 0 < s < 4:
                for dr in range(2):
                    for dc in range(2):
                        if blk[dr, dc] == 0:
                            rgb[2 * mr + dr, 2 * mc + dc] = [0.99, 0.78, 0.42]  # Partial mega-cell
    return rgb


def render_map_animation(m, fig_dir, presenter, n_frames=140, fps=20, save_mp4=False):
    name = m["name"]
    rows, cols = m["rows"], m["cols"]
    grid = np.array([[1 if ch == "#" else 0 for ch in line] for line in m["grid"]], dtype=int)
    free_cells = max(1, int(m["free_cells"]))

    dfs_pts = np.array(m["dfs_path"], dtype=int)
    opt_pts = np.array(m["opt_path"], dtype=int)
    max_len = max(len(dfs_pts), len(opt_pts))
    if max_len < 2:
        return

    dfs_turns_cum = cumulative_turns(dfs_pts)
    opt_turns_cum = cumulative_turns(opt_pts)

    # Reduce frame count proportionally for tiny paths (e.g. 16room_000_crop64 with 197 steps)
    eff_frames = min(n_frames, max(45, max_len))
    step_indices = np.unique(np.round(np.linspace(0, max_len - 1, eff_frames)).astype(int))
    # Hold the final completed frame for ~1.5 seconds so viewers can compare final numbers
    hold_frames = [step_indices[-1]] * int(fps * 1.5)
    frame_schedule = np.concatenate([step_indices, hold_frames])

    base_rgb = make_base_rgb(grid)
    dfs_buf = base_rgb.copy()
    opt_buf = base_rgb.copy()
    dfs_last_painted = [0]
    opt_last_painted = [0]
    dfs_seen = np.zeros((rows, cols), dtype=bool)
    opt_seen = np.zeros((rows, cols), dtype=bool)

    fig, axes = plt.subplots(1, 2, figsize=(11.2, 6.2), facecolor="#ffffff")
    fig.subplots_adjust(left=0.03, right=0.97, top=0.80, bottom=0.09, wspace=0.06)

    im_dfs = axes[0].imshow(dfs_buf, origin="upper", interpolation="nearest")
    im_opt = axes[1].imshow(opt_buf, origin="upper", interpolation="nearest")

    line_dfs, = axes[0].plot([], [], color="#0369a1", linewidth=max(0.9, 1.9 - rows / 70.0), alpha=0.92)
    line_opt, = axes[1].plot([], [], color="#047857", linewidth=max(0.9, 1.9 - rows / 70.0), alpha=0.92)

    head_dfs = axes[0].scatter([], [], color="#ef4444", s=46, zorder=6, edgecolors="white", linewidths=0.8)
    head_opt = axes[1].scatter([], [], color="#ef4444", s=46, zorder=6, edgecolors="white", linewidths=0.8)

    for ax in axes:
        ax.set_xticks([])
        ax.set_yticks([])
        ax.scatter([m["start"][1]], [m["start"][0]], color="#111827", marker="s", s=22, zorder=5)

    title_dfs = axes[0].set_title("", fontsize=10.5, fontweight="bold", pad=8)
    title_opt = axes[1].set_title("", fontsize=10.5, fontweight="bold", pad=8)

    red_pct = 100.0 * (m["dfs_turns"] - m["opt_turns"]) / max(1, m["dfs_turns"])
    fig.suptitle(
        f"{name} — So sánh độ phủ & số lần quay: STC-DFS vs STC-Opt (−{red_pct:.1f}% turns)",
        fontsize=12.5, fontweight="bold", y=0.955, color="#0f172a"
    )
    fig.text(
        0.5, 0.895,
        f"Người trình bày: {presenter}  |  CO5115 — Advanced Algorithms (Chủ đề 6: CCPP)  |  Overlap = 0%",
        ha="center", va="center", fontsize=9.5, color="#334155"
    )

    legend_handles = [
        Patch(facecolor="#243045", edgecolor="none", label="Vật cản"),
        Patch(facecolor="#fcc76b", edgecolor="none", label=f"Ô bỏ sót (partial: {m['omitted_partial']})"),
        Patch(facecolor="#bae6fd", edgecolor="none", label="Đã phủ (STC-DFS)"),
        Patch(facecolor="#a7f3d0", edgecolor="none", label="Đã phủ (STC-Opt)"),
    ]
    fig.legend(handles=legend_handles, loc="lower center", ncol=4, frameon=False,
               fontsize=9, bbox_to_anchor=(0.5, 0.015))

    def paint_upto(buf, seen, pts, last_ref, upto, tint):
        for k in range(last_ref[0], upto + 1):
            r, c = pts[k, 0], pts[k, 1]
            if not seen[r, c]:
                seen[r, c] = True
                buf[r, c] = tint
        last_ref[0] = max(last_ref[0], upto + 1)

    def init():
        line_dfs.set_data([], [])
        line_opt.set_data([], [])
        head_dfs.set_offsets(np.empty((0, 2)))
        head_opt.set_offsets(np.empty((0, 2)))
        return im_dfs, im_opt, line_dfs, line_opt, head_dfs, head_opt, title_dfs, title_opt

    def update(step_idx):
        di = min(int(step_idx), len(dfs_pts) - 1)
        oi = min(int(step_idx), len(opt_pts) - 1)

        paint_upto(dfs_buf, dfs_seen, dfs_pts, dfs_last_painted, di, [0.73, 0.90, 0.99])
        paint_upto(opt_buf, opt_seen, opt_pts, opt_last_painted, oi, [0.65, 0.95, 0.82])
        im_dfs.set_data(dfs_buf)
        im_opt.set_data(opt_buf)

        line_dfs.set_data(dfs_pts[:di + 1, 1], dfs_pts[:di + 1, 0])
        line_opt.set_data(opt_pts[:oi + 1, 1], opt_pts[:oi + 1, 0])

        head_dfs.set_offsets([[dfs_pts[di, 1], dfs_pts[di, 0]]])
        head_opt.set_offsets([[opt_pts[oi, 1], opt_pts[oi, 0]]])

        dfs_cov = 100.0 * int(dfs_seen.sum()) / free_cells
        opt_cov = 100.0 * int(opt_seen.sum()) / free_cells
        dt = int(m["dfs_turns"]) if di == len(dfs_pts) - 1 else int(dfs_turns_cum[di])
        ot = int(m["opt_turns"]) if oi == len(opt_pts) - 1 else int(opt_turns_cum[oi])

        title_dfs.set_text(
            f"STC-DFS  |  Bước: {di}/{len(dfs_pts)-1}  |  Cov: {dfs_cov:.1f}%  |  Turns: {dt}"
        )
        title_opt.set_text(
            f"STC-Opt  |  Bước: {oi}/{len(opt_pts)-1}  |  Cov: {opt_cov:.1f}%  |  Turns: {ot}"
        )
        return im_dfs, im_opt, line_dfs, line_opt, head_dfs, head_opt, title_dfs, title_opt

    anim = FuncAnimation(fig, update, frames=frame_schedule, init_func=init, blit=False, interval=1000 / fps)

    safe_name = name.replace("-", "_")
    gif_path = os.path.join(fig_dir, f"anim_{safe_name}.gif")
    anim.save(gif_path, writer=PillowWriter(fps=fps), dpi=110)
    print(f"[GIF] Saved {gif_path} ({os.path.getsize(gif_path) / 1024:.1f} KB)")

    if save_mp4:
        mp4_path = os.path.join(fig_dir, f"anim_{safe_name}.mp4")
        writer = FFMpegWriter(fps=fps, bitrate=1800, codec="libx264")
        anim.save(mp4_path, writer=writer, dpi=120)
        print(f"[MP4] Saved {mp4_path} ({os.path.getsize(mp4_path) / 1024:.1f} KB)")

    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("results_dir", nargs="?", default="results")
    parser.add_argument("--presenter", default="Đinh Hoàng Duy Khánh")
    parser.add_argument("--frames", type=int, default=140)
    parser.add_argument("--fps", type=int, default=20)
    args = parser.parse_args()

    demo_path = os.path.join(args.results_dir, "stc_demo_paths.json")
    fig_dir = os.path.join(args.results_dir, "figures")
    os.makedirs(fig_dir, exist_ok=True)

    with open(demo_path, encoding="utf-8") as f:
        data = json.load(f)

    has_ffmpeg = shutil.which("ffmpeg") is not None
    print(f"Rendering {len(data['maps'])} animations (ffmpeg={'yes' if has_ffmpeg else 'no'})...")
    for m in data["maps"]:
        render_map_animation(m, fig_dir, args.presenter, n_frames=args.frames, fps=args.fps, save_mp4=has_ffmpeg)


if __name__ == "__main__":
    main()
