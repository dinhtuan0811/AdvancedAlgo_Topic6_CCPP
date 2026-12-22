"""Generate publication-quality figures and summary stats from real STC benchmark CSVs.

Usage:
    python scripts/plot_stc_results.py [results_dir]
"""
import csv
import json
import math
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import wilcoxon

RESULTS_DIR = sys.argv[1] if len(sys.argv) > 1 else "results"
FIG_DIR = os.path.join(RESULTS_DIR, "figures")
os.makedirs(FIG_DIR, exist_ok=True)

plt.rcParams.update({
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "axes.labelsize": 10,
    "legend.fontsize": 9,
    "figure.dpi": 160,
    "savefig.bbox": "tight",
    "axes.grid": True,
    "grid.alpha": 0.25,
})

ALGO_ORDER = ["STC-DFS", "STC-BFS", "STC-H-Bias", "STC-Straight", "STC-Opt"]
ALGO_COLORS = {
    "STC-DFS": "#64748b",
    "STC-BFS": "#0ea5e9",
    "STC-H-Bias": "#f59e0b",
    "STC-Straight": "#8b5cf6",
    "STC-Opt": "#10b981",
}


def load_csv(name):
    with open(os.path.join(RESULTS_DIR, name), encoding="utf-8") as f:
        return list(csv.DictReader(f))


def ols_loglog(xs, ys):
    lx = np.log(np.array(xs, dtype=float))
    ly = np.log(np.array(ys, dtype=float))
    slope, intercept = np.polyfit(lx, ly, 1)
    pred = slope * lx + intercept
    r2 = 1.0 - np.sum((ly - pred) ** 2) / np.sum((ly - np.mean(ly)) ** 2)
    return slope, intercept, r2


def plot_fig1_demo_paths():
    demo_path = os.path.join(RESULTS_DIR, "stc_demo_paths.json")
    if not os.path.exists(demo_path):
        return
    with open(demo_path, encoding="utf-8") as f:
        data = json.load(f)
    maps = data.get("maps", [])
    if not maps:
        return

    fig, axes = plt.subplots(len(maps), 2, figsize=(10.5, 4.4 * len(maps)))
    if len(maps) == 1:
        axes = np.array([axes])

    for i, m in enumerate(maps):
        rows, cols = m["rows"], m["cols"]
        grid = np.array([[1 if ch == "#" else 0 for ch in line] for line in m["grid"]])

        # Identify partial 2x2 mega-cells (amber overlay) to visually demonstrate STC omission.
        partial_mask = np.zeros_like(grid, dtype=float)
        for mr in range(rows // 2):
            for mc in range(cols // 2):
                blk = grid[2 * mr:2 * mr + 2, 2 * mc:2 * mc + 2]
                s = int(blk.sum())
                if 0 < s < 4:
                    for dr in range(2):
                        for dc in range(2):
                            if blk[dr, dc] == 0:
                                partial_mask[2 * mr + dr, 2 * mc + dc] = 1.0

        for j, (key, label, turns) in enumerate([
            ("dfs_path", "STC-DFS", m["dfs_turns"]),
            ("opt_path", "STC-Opt", m["opt_turns"]),
        ]):
            ax = axes[i, j]
            ax.grid(False)
            rgb = np.ones((rows, cols, 3), dtype=float) * 0.98
            rgb[grid == 1] = [0.16, 0.20, 0.27]          # Obstacles: dark slate
            rgb[partial_mask == 1] = [0.99, 0.78, 0.45]  # Omitted partial free cells: amber
            ax.imshow(rgb, origin="upper", interpolation="nearest")

            pts = np.array(m[key])
            if len(pts) > 0:
                ax.plot(pts[:, 1], pts[:, 0], color="#0284c7" if j == 0 else "#059669",
                        linewidth=max(0.7, 2.2 - rows / 60.0), alpha=0.92)
                ax.scatter([m["start"][1]], [m["start"][0]], color="#ef4444", s=26, zorder=5, label="Start")

            cov_pct = 100.0 * m["covered_cells"] / m["free_cells"] if m["free_cells"] else 0.0
            ax.set_title(
                f"{m['name']} — {label}\n"
                f"Turns: {turns} | Cov: {cov_pct:.1f}% | Omitted partial: {m['omitted_partial']}"
            )
            ax.set_xticks([])
            ax.set_yticks([])

    fig.suptitle("STC-DFS vs STC-Opt trên bản đồ MovingAI & sơ đồ mặt bằng (vàng = ô tự do bị bỏ sót do partial mega-cell)",
                 fontsize=11, fontweight="bold", y=1.01)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig1_stc_path_demo.png"))
    plt.close(fig)


def plot_fig2_turn_comparison(diag_rows):
    groups = defaultdict(list)
    for r in diag_rows:
        groups[(r["map_type"], r["algorithm"])].append(int(r["actual_turns"]))

    map_types = [mt for mt in ["movingai_room", "movingai_maze", "floorplan", "room", "multi_room", "maze"]
                 if any((mt, a) in groups for a in ALGO_ORDER)]
    labels = {
        "movingai_room": "MovingAI\nRoom",
        "movingai_maze": "MovingAI\nMaze",
        "floorplan": "Office\nFloorplan",
        "room": "Synthetic\nRoom (2×2)",
        "multi_room": "Synthetic\nMulti-room",
        "maze": "Synthetic\nMaze (2×2)",
    }

    # Normalize each map's turns relative to STC-DFS (= 100%) so all resolutions combine cleanly.
    by_map = defaultdict(dict)
    for r in diag_rows:
        by_map[(r["map_type"], r["map_name"])][r["algorithm"]] = int(r["actual_turns"])

    norm_groups = defaultdict(list)
    for (mt, mn), d in by_map.items():
        base = d.get("STC-DFS")
        if not base:
            continue
        for a in ALGO_ORDER:
            if a in d:
                norm_groups[(mt, a)].append(100.0 * d[a] / base)

    fig, ax = plt.subplots(figsize=(11.5, 4.8))
    x = np.arange(len(map_types))
    w = 0.16
    global_top = 110.0
    for idx, algo in enumerate(ALGO_ORDER):
        meds, lo_err, hi_err = [], [], []
        for mt in map_types:
            vals = norm_groups[(mt, algo)]
            if vals:
                q25, med, q75 = np.percentile(vals, [25, 50, 75])
                meds.append(med)
                lo_err.append(med - q25)
                hi_err.append(q75 - med)
                global_top = max(global_top, q75 + 10.0)
            else:
                meds.append(0)
                lo_err.append(0)
                hi_err.append(0)
        bars = ax.bar(x + (idx - 2) * w, meds, width=w, color=ALGO_COLORS[algo], label=algo,
                      yerr=[lo_err, hi_err], capsize=2.5, error_kw={"elinewidth": 0.9, "ecolor": "#1f2937"})
        if algo == "STC-Opt":
            for b, v, he in zip(bars, meds, hi_err):
                ax.text(b.get_x() + b.get_width() / 2, v + he + 2.2, f"{v:.0f}%",
                        ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#065f46")

    ax.axhline(100.0, color="#334155", linestyle="--", linewidth=0.9, alpha=0.7)
    ax.set_xticks(x)
    ax.set_xticklabels([labels[mt] for mt in map_types])
    ax.set_ylabel("Số lần quay chuẩn hóa (% so với STC-DFS)")
    ax.set_ylim(0, global_top)
    ax.set_title("So sánh số lần quay tương đối giữa các chiến lược cây khung STC & STC-Opt (median + IQR)")
    ax.legend(ncol=5, loc="upper center", bbox_to_anchor=(0.5, -0.14))
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig2_turn_comparison.png"))
    plt.close(fig)


def plot_fig3_scaling_and_profiling(scale_rows, prof_rows):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.4))

    Ns = [int(r["free_cells"]) for r in scale_rows]
    ts = [float(r["runtime_ms"]) for r in scale_rows]
    mems = [int(r["peak_memory_bytes"]) / 1024.0 for r in scale_rows]

    slope_t, int_t, r2_t = ols_loglog(Ns, ts)
    slope_m, int_m, r2_m = ols_loglog(Ns, mems)

    ax1.loglog(Ns, ts, "o-", color="#0284c7", linewidth=2, markersize=6, label="Runtime STC-DFS (median, ms)")
    fit_t = np.exp(int_t) * np.array(Ns, dtype=float) ** slope_t
    ax1.loglog(Ns, fit_t, "--", color="#ef4444", linewidth=1.3,
               label=f"OLS fit: N^{slope_t:.3f} (R²={r2_t:.4f})")
    ax1.set_xlabel("Số ô lưới N (log scale)")
    ax1.set_ylabel("Runtime median (ms, log scale)")
    ax1.set_title(f"Scaling thời gian chạy O(N)\n(Memory fit: N^{slope_m:.4f}, R²={r2_m:.5f})")
    ax1.legend(loc="upper left")

    # Phase profiling stacked bars for STC-DFS
    dfs_prof = [r for r in prof_rows if r["algorithm"] == "STC-DFS"]
    sizes_lbl = [f"{r['size']}×{r['size']}" for r in dfs_prof]
    coarse = np.array([float(r["coarse_build_ms"]) for r in dfs_prof])
    tree = np.array([float(r["tree_or_init_ms"]) for r in dfs_prof])
    trace = np.array([float(r["path_trace_ms"]) for r in dfs_prof])
    verify = np.array([float(r["verify_ms"]) for r in dfs_prof])
    tot = coarse + tree + trace + verify
    tot = np.where(tot > 0, tot, 1.0)

    xp = np.arange(len(sizes_lbl))
    ax2.bar(xp, 100.0 * coarse / tot, color="#f59e0b", label="Coarse 2×2")
    ax2.bar(xp, 100.0 * tree / tot, bottom=100.0 * coarse / tot, color="#0284c7", label="Spanning tree")
    ax2.bar(xp, 100.0 * trace / tot, bottom=100.0 * (coarse + tree) / tot, color="#10b981", label="Trace cycle")
    ax2.bar(xp, 100.0 * verify / tot, bottom=100.0 * (coarse + tree + trace) / tot, color="#94a3b8", label="Self-verify")
    ax2.set_xticks(xp)
    ax2.set_xticklabels(sizes_lbl)
    ax2.set_ylabel("Tỉ trọng thời gian (%)")
    ax2.set_ylim(0, 105)
    ax2.set_title("Phân rã profiling các pha của STC-DFS")
    ax2.legend(ncol=2, loc="upper center", bbox_to_anchor=(0.5, -0.15))

    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig3_loglog_scaling.png"))
    plt.close(fig)


def plot_fig4_partial_omission(partial_rows, metrics_rows):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.3))

    # Left: synthetic thin obstacles
    for sz, col in [(32, "#0284c7"), (64, "#f97316")]:
        sub = [r for r in partial_rows if r["source"] == "synthetic_thin" and int(r["rows"]) == sz]
        sub.sort(key=lambda r: int(r["partial_mega"]))
        xs = [int(r["partial_mega"]) for r in sub]
        ys = [100.0 * int(r["visited_mega"]) * 4 /
              (int(r["visited_mega"]) * 4 + int(r["omitted_partial_subcells"]) + int(r["omitted_disconnected_subcells"]))
              for r in sub]
        ax1.plot(xs, ys, "o-", color=col, linewidth=2, markersize=6, label=f"Room {sz}×{sz} (vật cản mảnh)")
    ax1.set_xlabel("Số partial 2×2 mega-cell")
    ax1.set_ylabel("Tỉ lệ ô tự do được phủ (%)")
    ax1.set_title("Coverage suy giảm theo số partial mega-cell")
    ax1.legend()

    # Right: Real MovingAI & Floorplan coverage vs partial/disconnected omission
    mai = [r for r in metrics_rows if r["algorithm"] == "STC-DFS" and r["map_type"] in ("movingai_room", "movingai_maze", "floorplan")]
    mai.sort(key=lambda r: float(r["coverage_pct"]))
    names = [r["map_name"].replace("floorplan_office_", "office_") for r in mai]
    covs = [float(r["coverage_pct"]) for r in mai]
    rcovs = [float(r["reachable_coverage_pct"]) for r in mai]
    y = np.arange(len(names))
    ax2.barh(y - 0.18, covs, height=0.36, color="#ef4444", alpha=0.85, label="Total free coverage (%)")
    ax2.barh(y + 0.18, rcovs, height=0.36, color="#0ea5e9", alpha=0.85, label="Reachable coverage (%)")
    ax2.set_yticks(y)
    ax2.set_yticklabels(names, fontsize=7.5)
    ax2.set_xlabel("Coverage (%)")
    ax2.set_xlim(0, 108)
    ax2.set_title("STC cổ điển trên MovingAI & Floorplan thật")
    ax2.legend(fontsize=8)

    # Also dump native 512x512 MovingAI timing note? Skip in plots for readability.
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig4_partial_omission.png"))
    plt.close(fig)


def plot_fig5_ablation_and_gap(abl_rows, gap_rows):
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.3))

    # Left: max_passes convergence curve (normalized vs max_passes=0)
    mp_rows = [r for r in abl_rows if r["experiment"] == "max_passes"]
    for mn, col in [("tune_open_room_64", "#0284c7"), ("tune_multi_room_64", "#10b981"), ("tune_maze_64", "#f59e0b")]:
        sub = sorted([r for r in mp_rows if r["map_name"] == mn], key=lambda r: int(r["setting"]))
        if not sub:
            continue
        base_t = float(sub[0]["turns"])
        xs = [str(r["setting"]) for r in sub]
        ys = [100.0 * (base_t - float(r["turns"])) / base_t if base_t else 0.0 for r in sub]
        ax1.plot(xs, ys, "o-", color=col, linewidth=2, markersize=6, label=mn.replace("tune_", ""))
    ax1.set_xlabel("Giới hạn vòng lặp hoán đổi cạnh (max_passes)")
    ax1.set_ylabel("Giảm thêm số lần quay so với init (%)")
    ax1.set_title("Độ nhạy tham số max_passes (tuning seed = 7)")
    ax1.legend()

    # Right: Exact optimality gap on small grids
    names = [r["instance"] for r in gap_rows]
    gap_dfs = [float(r["gap_dfs_pct"]) for r in gap_rows]
    gap_bfs = [float(r["gap_bfs_pct"]) for r in gap_rows]
    gap_opt = [float(r["gap_stc_opt_pct"]) for r in gap_rows]
    x = np.arange(len(names))
    w = 0.26
    ax2.bar(x - w, gap_dfs, width=w, color=ALGO_COLORS["STC-DFS"], label="STC-DFS")
    ax2.bar(x, gap_bfs, width=w, color=ALGO_COLORS["STC-BFS"], label="STC-BFS")
    ax2.bar(x + w, gap_opt, width=w, color=ALGO_COLORS["STC-Opt"], label="STC-Opt")
    ax2.set_xticks(x)
    ax2.set_xticklabels(names, rotation=28, ha="right", fontsize=8)
    ax2.set_ylabel("Optimality gap so với OPT (%)")
    ax2.set_title("Optimality gap trên instance nhỏ (branch-and-bound)")
    ax2.set_ylim(0, 58)
    ax2.legend(ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.26))

    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, "fig5_ablation_and_gap.png"))
    plt.close(fig)


def print_summary(metrics_rows, diag_rows, scale_rows, gap_rows):
    print(f"Loaded {len(metrics_rows)} metric rows, {len(diag_rows)} diag rows")
    inv = sum(int(r["invalid_moves"]) != 0 for r in metrics_rows)
    ov = sum(int(r["overlap_visits"]) != 0 for r in metrics_rows)
    mm = sum(int(d["formula_turns"]) != int(d["actual_turns"]) for d in diag_rows)
    print(f"Integrity: invalid_moves_nonzero={inv}, overlap_nonzero={ov}, formula_mismatch={mm}")

    by_map = defaultdict(dict)
    for r in metrics_rows:
        by_map[r["map_name"]][r["algorithm"]] = r

    for subset_name, predicate in [
        ("ALL MAPS", lambda d: True),
        ("MOVINGAI + FLOORPLAN ONLY", lambda d: d["STC-DFS"]["map_type"] in ("movingai_room", "movingai_maze", "floorplan") if False else False),
    ]:
        pass

    # Build type lookup
    mtype_map = {r["map_name"]: r["map_type"] for r in metrics_rows}

    for label, filt in [
        ("ALL BENCHMARK MAPS", lambda mn: True),
        ("REAL MOVINGAI + FLOORPLAN", lambda mn: mtype_map[mn] in ("movingai_room", "movingai_maze", "floorplan")),
        ("SYNTHETIC 2x2 MAPS", lambda mn: mtype_map[mn] in ("room", "multi_room", "maze")),
    ]:
        print(f"\n--- {label} ---")
        for base in ["STC-DFS", "STC-BFS", "STC-H-Bias", "STC-Straight"]:
            diffs, pcts = [], []
            w = t = l = 0
            for mn, d in by_map.items():
                if not filt(mn) or base not in d or "STC-Opt" not in d:
                    continue
                tb, to = int(d[base]["turn_count"]), int(d["STC-Opt"]["turn_count"])
                diffs.append(tb - to)
                pcts.append(100.0 * (tb - to) / tb if tb else 0.0)
                if to < tb: w += 1
                elif to == tb: t += 1
                else: l += 1
            if not pcts:
                continue
            p_str = "n/a"
            if any(x != 0 for x in diffs):
                stat, pv = wilcoxon(diffs, alternative="greater")
                p_str = f"W={stat:.1f}, p={pv:.3e}"
            print(f"  STC-Opt vs {base:12s}: W/T/L={w}/{t}/{l}, mean_red={np.mean(pcts):.2f}%, med_red={np.median(pcts):.2f}% ({p_str})")

    Ns = [int(r["free_cells"]) for r in scale_rows]
    ts = [float(r["runtime_ms"]) for r in scale_rows]
    mems = [int(r["peak_memory_bytes"]) for r in scale_rows]
    st, _, r2t = ols_loglog(Ns, ts)
    sm, _, r2m = ols_loglog(Ns, mems)
    print(f"\nScaling: runtime ~ N^{st:.4f} (R^2={r2t:.5f}), memory ~ N^{sm:.4f} (R^2={r2m:.5f})")

    print("\n--- EXACT OPTIMALITY GAP ---")
    for g in gap_rows:
        print(f"  {g['instance']:20s} V={g['mega_nodes']:>2s} proven={g['proven_optimal']} "
              f"OPT={g['opt_turns']:>2s} DFS={g['dfs_turns']:>2s} ({g['gap_dfs_pct']}%) "
              f"BFS={g['bfs_turns']:>2s} ({g['gap_bfs_pct']}%) "
              f"STC-Opt={g['stc_opt_turns']:>2s} ({g['gap_stc_opt_pct']}%)")


def main():
    metrics_rows = load_csv("stc_metrics.csv")
    diag_rows = load_csv("stc_diagnostics.csv")
    scale_rows = load_csv("stc_scaling.csv")
    prof_rows = load_csv("stc_profiling.csv")
    partial_rows = load_csv("stc_partial_omission.csv")
    abl_rows = load_csv("stc_ablation.csv")
    gap_rows = load_csv("stc_optimality_gap.csv")

    print_summary(metrics_rows, diag_rows, scale_rows, gap_rows)
    plot_fig1_demo_paths()
    plot_fig2_turn_comparison(diag_rows)
    plot_fig3_scaling_and_profiling(scale_rows, prof_rows)
    plot_fig4_partial_omission(partial_rows, metrics_rows)
    plot_fig5_ablation_and_gap(abl_rows, gap_rows)
    print(f"\nSaved 5 figures to {FIG_DIR}/")


if __name__ == "__main__":
    main()
