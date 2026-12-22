#include "ccpp/grid.h"
#include "ccpp/metrics.h"
#include "ccpp/stc.h"
#include "ccpp/stc_opt.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace ccpp;
namespace fs = std::filesystem;

struct MapSpec {
    std::string name;
    std::string type;
    std::string source;
    Grid grid;
    uint32_t seed;
    Cell start;
    bool has_explicit_start = false;
};

struct TimingSummary {
    double median = 0.0;
    double q25 = 0.0;
    double q75 = 0.0;
    double iqr = 0.0;
};

static double percentile_sorted(const std::vector<double>& v, double p) {
    if (v.empty()) return 0.0;
    const double idx = p * static_cast<double>(v.size() - 1);
    const size_t lo = static_cast<size_t>(std::floor(idx));
    const size_t hi = std::min(v.size() - 1, lo + 1);
    const double frac = idx - static_cast<double>(lo);
    return v[lo] * (1.0 - frac) + v[hi] * frac;
}

static TimingSummary summarize_ms(std::vector<double> vals) {
    TimingSummary s;
    if (vals.empty()) return s;
    std::sort(vals.begin(), vals.end());
    s.q25 = percentile_sorted(vals, 0.25);
    s.median = percentile_sorted(vals, 0.50);
    s.q75 = percentile_sorted(vals, 0.75);
    s.iqr = s.q75 - s.q25;
    return s;
}

static void write_stc_detail_header(const std::string& filepath) {
    std::ofstream out(filepath, std::ios::trunc);
    out << "map_name,map_type,source,seed,algorithm,rows,cols,mega_cells,free_mega,partial_mega,"
           "visited_mega,omitted_partial_subcells,omitted_disconnected_subcells,"
           "straight_pass,bends,leaves,t_junctions,crosses,formula_turns,actual_turns,"
           "swaps_accepted,passes_run,median_runtime_ms,q25_ms,q75_ms,iqr_ms,peak_memory_bytes\n";
}

static void append_stc_detail_row(const std::string& filepath, const MapSpec& ms,
                                  const std::string& algo, const StcStats& st,
                                  size_t actual_turns, size_t swaps, int passes,
                                  const TimingSummary& ts, size_t peak_mem) {
    std::ofstream out(filepath, std::ios::app);
    out << ms.name << ',' << ms.type << ',' << ms.source << ',' << ms.seed << ',' << algo << ','
        << ms.grid.rows() << ',' << ms.grid.cols() << ','
        << st.total_mega_cells << ',' << st.free_mega_cells << ',' << st.partial_mega_cells << ','
        << st.visited_mega_cells << ',' << st.omitted_free_in_partial << ','
        << st.omitted_free_in_disconnected << ','
        << st.straight_pass_nodes << ',' << st.bend_nodes << ',' << st.leaf_nodes << ','
        << st.t_junction_nodes << ',' << st.cross_nodes << ','
        << st.formula_turns << ',' << actual_turns << ','
        << swaps << ',' << passes << ','
        << std::fixed << std::setprecision(6) << ts.median << ','
        << ts.q25 << ',' << ts.q75 << ',' << ts.iqr << ','
        << peak_mem << '\n';
}

static void dump_demo_json(const std::string& filepath, const std::vector<MapSpec>& demo_maps) {
    std::ofstream out(filepath, std::ios::trunc);
    out << "{\n  \"maps\": [\n";
    for (size_t i = 0; i < demo_maps.size(); ++i) {
        const auto& ms = demo_maps[i];
        const Cell start = ms.has_explicit_start ? ms.start : find_largest_free_mega_start(ms.grid);
        StcResult dfs = run_stc(ms.grid, start, StcOptions{StcOrder::CCW, StcTreeStrategy::DFS, true, 0});
        StcOptResult opt = run_stc_opt(ms.grid, start);

        out << "    {\n";
        out << "      \"name\": \"" << ms.name << "\",\n";
        out << "      \"type\": \"" << ms.type << "\",\n";
        out << "      \"rows\": " << ms.grid.rows() << ",\n";
        out << "      \"cols\": " << ms.grid.cols() << ",\n";
        out << "      \"start\": [" << start.r << "," << start.c << "],\n";
        out << "      \"dfs_turns\": " << dfs.stats.formula_turns << ",\n";
        out << "      \"opt_turns\": " << opt.stats.formula_turns << ",\n";
        out << "      \"free_cells\": " << ms.grid.free_count() << ",\n";
        out << "      \"covered_cells\": " << (dfs.stats.visited_mega_cells * 4) << ",\n";
        out << "      \"partial_mega\": " << dfs.stats.partial_mega_cells << ",\n";
        out << "      \"omitted_partial\": " << dfs.stats.omitted_free_in_partial << ",\n";
        out << "      \"grid\": [";
        for (int r = 0; r < ms.grid.rows(); ++r) {
            if (r > 0) out << ",";
            out << "\"";
            for (int c = 0; c < ms.grid.cols(); ++c) {
                out << (ms.grid.is_obstacle(r, c) ? '#' : '.');
            }
            out << "\"";
        }
        out << "],\n";
        auto write_path = [&](const char* key, const std::vector<Cell>& p) {
            out << "      \"" << key << "\": [";
            for (size_t k = 0; k < p.size(); ++k) {
                if (k > 0) out << ",";
                out << "[" << p[k].r << "," << p[k].c << "]";
            }
            out << "]";
        };
        write_path("dfs_path", dfs.coverage.path);
        out << ",\n";
        write_path("opt_path", opt.coverage.path);
        out << "\n    }" << (i + 1 < demo_maps.size() ? "," : "") << "\n";
    }
    out << "  ]\n}\n";
}

int main(int argc, char** argv) {
    const std::string out_dir = (argc > 1) ? argv[1] : "results";
    const std::string maps_dir = (argc > 2) ? argv[2] : "maps";
    fs::create_directories(out_dir);

    const std::string metrics_csv = out_dir + "/stc_metrics.csv";
    const std::string detail_csv = out_dir + "/stc_diagnostics.csv";
    const std::string partial_csv = out_dir + "/stc_partial_omission.csv";
    const std::string scaling_csv = out_dir + "/stc_scaling.csv";
    const std::string profiling_csv = out_dir + "/stc_profiling.csv";
    const std::string ablation_csv = out_dir + "/stc_ablation.csv";
    const std::string gap_csv = out_dir + "/stc_optimality_gap.csv";
    const std::string demo_json = out_dir + "/stc_demo_paths.json";

    write_metrics_csv_header(metrics_csv);
    write_stc_detail_header(detail_csv);
    write_stc_detail_header(partial_csv);
    write_metrics_csv_header(scaling_csv);

    // Save deterministic office floorplan .map files for team reproducibility.
    if (fs::exists(maps_dir)) {
        generate_office_floorplan(64, 64).save_movingai_map(maps_dir + "/floorplan_office_64.map");
        generate_office_floorplan(128, 128).save_movingai_map(maps_dir + "/floorplan_office_128.map");
    }

    // 1. Assemble benchmark suite:
    //    (a) Official MovingAI room & maze maps downsampled to 32, 64, 128 (majority pooling).
    //    (b) Realistic office floorplan (64, 128).
    //    (c) Synthetic 2x2-aligned maps (reporting seeds {42, 101, 2026}; tuning seed {7} kept separate).
    std::vector<MapSpec> maps;
    std::vector<MapSpec> demo_maps;

    const std::vector<std::pair<std::string, std::string>> movingai_files = {
        {"8room_000.map", "movingai_room"},
        {"16room_000.map", "movingai_room"},
        {"32room_000.map", "movingai_room"},
        {"maze512-2-0.map", "movingai_maze"},
        {"maze512-4-0.map", "movingai_maze"},
        {"maze512-8-0.map", "movingai_maze"}
    };

    // Crop a sub-region [r0..r0+h, c0..c0+w) without distorting MovingAI 1-pixel walls.
    auto crop_grid = [](const Grid& src, int r0, int c0, int h, int w) {
        Grid out(h, w, 0);
        for (int r = 0; r < h; ++r) {
            for (int c = 0; c < w; ++c) {
                out.set_obstacle(r, c, src.is_obstacle(r0 + r, c0 + c));
            }
        }
        return out;
    };

    for (const auto& [fname, mtype] : movingai_files) {
        const std::string full = maps_dir + "/movingai/" + fname;
        if (!fs::exists(full)) {
            std::cerr << "[WARN] Missing MovingAI map: " << full << "\n";
            continue;
        }
        Grid raw = Grid::load_movingai_map(full);
        const std::string stem = fs::path(fname).stem().string();

        // (a) Unmodified native MovingAI crops (preserves exact 1-pixel walls and real partial mega-cells).
        for (int sz : {64, 128}) {
            if (sz > raw.rows() || sz > raw.cols()) continue;
            Grid cr = crop_grid(raw, 0, 0, sz, sz);
            if (cr.free_count() == 0) continue;
            Cell st = find_largest_free_mega_start(cr);
            StcResult probe = run_stc(cr, st);
            if (!probe.coverage.success) continue;
            MapSpec spec{stem + "_crop" + std::to_string(sz), mtype, "movingai_crop", cr, 0, st, true};
            maps.push_back(spec);
            if ((stem == "16room_000" && sz == 64) || (stem == "maze512-8-0" && sz == 64)) {
                demo_maps.push_back(spec);
            }
        }

        // (b) Conservative wall-preserving downsampling (obs_fraction >= 0.01 keeps every wall intact).
        const int ds_sz = (stem == "16room_000" || stem == "32room_000" || stem == "maze512-8-0") ? 128 : 256;
        if (raw.rows() >= ds_sz && raw.cols() >= ds_sz) {
            Grid ds = downsample_grid(raw, ds_sz, ds_sz, 0.01);
            if (ds.free_count() > 0) {
                Cell st = find_largest_free_mega_start(ds);
                StcResult probe = run_stc(ds, st);
                if (probe.coverage.success && ds_sz <= 128) {
                    maps.push_back({stem + "_consds" + std::to_string(ds_sz), mtype, "movingai_cons_ds", ds, 0, st, true});
                }
            }
        }
    }

    // Office floorplan maps (realistic thin walls + doorways + desks + pillars)
    for (int sz : {64, 128}) {
        Grid fp = generate_office_floorplan(sz, sz);
        Cell st = find_largest_free_mega_start(fp);
        MapSpec spec{"floorplan_office_" + std::to_string(sz), "floorplan", "office_fp", fp, 0, st, true};
        maps.push_back(spec);
        if (sz == 64) demo_maps.push_back(spec);
    }

    // Synthetic 2x2-aligned reporting suite (seeds 42, 101, 2026)
    const std::vector<int> sizes = {16, 32, 64, 128};
    const std::vector<uint32_t> report_seeds = {42, 101, 2026};
    for (int sz : sizes) {
        for (uint32_t seed : report_seeds) {
            const int blocks = std::max(2, sz / 8);
            Grid r = generate_open_room(sz, sz, blocks, seed);
            Grid mr = generate_multi_room(sz, sz, 2, 2, seed);
            Grid mz = generate_maze_map(sz, sz, 2, 0.30, seed);
            maps.push_back({"open_room_" + std::to_string(sz) + "_s" + std::to_string(seed),
                            "room", "synthetic_2x2", r, seed, r.find_first_free(), true});
            maps.push_back({"multi_room_" + std::to_string(sz) + "_s" + std::to_string(seed),
                            "multi_room", "synthetic_2x2", mr, seed, mr.find_first_free(), true});
            maps.push_back({"maze_braid_" + std::to_string(sz) + "_s" + std::to_string(seed),
                            "maze", "synthetic_2x2", mz, seed, mz.find_first_free(), true});
        }
    }

    const std::vector<StcTreeStrategy> strategies = {
        StcTreeStrategy::DFS,
        StcTreeStrategy::BFS,
        StcTreeStrategy::HORIZONTAL_BIAS,
        StcTreeStrategy::AUTO_STRAIGHT
    };

    const int timing_reps_stc = 30;
    std::cout << "=== Full STC & STC-Opt Benchmark (" << maps.size() << " maps, 30 timing reps) ===\n";

    for (const auto& ms : maps) {
        const Cell start = ms.has_explicit_start ? ms.start : find_largest_free_mega_start(ms.grid);

        for (auto strat : strategies) {
            std::vector<double> times;
            times.reserve(timing_reps_stc);
            StcResult last;
            for (int r = 0; r < timing_reps_stc; ++r) {
                last = run_stc(ms.grid, start, StcOptions{StcOrder::CCW, strat, true, 0});
                times.push_back(last.coverage.runtime_ms);
            }
            const TimingSummary ts = summarize_ms(times);
            last.coverage.runtime_ms = ts.median;
            CoverageMetrics m = evaluate_coverage(ms.grid, start, last.coverage);
            append_metrics_csv_row(metrics_csv, ms.name, ms.type, ms.seed, m);
            append_stc_detail_row(detail_csv, ms, m.algorithm, last.stats, m.turn_count, 0, 0,
                                  ts, m.peak_memory_bytes);
        }

        StcOptOptions opt_cfg;
        opt_cfg.max_passes = (ms.grid.rows() >= 128) ? 10 : 50;
        const int opt_reps = (ms.grid.rows() >= 128) ? 3 : 10;
        std::vector<double> opt_times;
        opt_times.reserve(static_cast<size_t>(opt_reps));
        StcOptResult opt_last;
        for (int r = 0; r < opt_reps; ++r) {
            opt_last = run_stc_opt(ms.grid, start, opt_cfg);
            opt_times.push_back(opt_last.coverage.runtime_ms);
        }
        const TimingSummary ts_opt = summarize_ms(opt_times);
        opt_last.coverage.runtime_ms = ts_opt.median;
        CoverageMetrics mo = evaluate_coverage(ms.grid, start, opt_last.coverage);
        append_metrics_csv_row(metrics_csv, ms.name, ms.type, ms.seed, mo);
        append_stc_detail_row(detail_csv, ms, mo.algorithm, opt_last.stats, mo.turn_count,
                              opt_last.opt.swaps_accepted, opt_last.opt.passes_run,
                              ts_opt, mo.peak_memory_bytes);
    }

    // 2. Partial mega-cell omission experiment (both synthetic thin walls & MovingAI conservative vs majority).
    for (int thin : {2, 6, 12, 20}) {
        Grid g32 = generate_partial_obstacle_room(32, 32, thin, 42);
        Grid g64 = generate_partial_obstacle_room(64, 64, thin * 2, 42);
        for (auto& spec : std::vector<MapSpec>{
                 {"partial_room_32_t" + std::to_string(thin), "partial_room", "synthetic_thin", g32, 42, Cell{0, 0}, true},
                 {"partial_room_64_t" + std::to_string(thin * 2), "partial_room", "synthetic_thin", g64, 42, Cell{0, 0}, true}}) {
            StcResult res = run_stc(spec.grid, spec.start);
            CoverageMetrics m = evaluate_coverage(spec.grid, spec.start, res.coverage);
            TimingSummary ts{m.runtime_ms, m.runtime_ms, m.runtime_ms, 0.0};
            append_stc_detail_row(partial_csv, spec, m.algorithm, res.stats, m.turn_count, 0, 0, ts, m.peak_memory_bytes);
        }
    }
    for (const auto& [fname, mtype] : movingai_files) {
        const std::string full = maps_dir + "/movingai/" + fname;
        if (!fs::exists(full)) continue;
        Grid raw = Grid::load_movingai_map(full);
        const std::string stem = fs::path(fname).stem().string();
        for (double thr : {0.50, 0.25, 0.01}) {
            Grid ds = downsample_grid(raw, 64, 64, thr);
            if (ds.free_count() == 0) continue;
            Cell st = find_largest_free_mega_start(ds);
            StcResult res = run_stc(ds, st);
            if (!res.coverage.success) continue;
            CoverageMetrics m = evaluate_coverage(ds, st, res.coverage);
            MapSpec spec{stem + "_ds64_t" + std::to_string(static_cast<int>(thr * 100)), mtype, "movingai_pooling", ds, 0, st, true};
            TimingSummary ts{m.runtime_ms, m.runtime_ms, m.runtime_ms, 0.0};
            append_stc_detail_row(partial_csv, spec, m.algorithm, res.stats, m.turn_count, 0, 0, ts, m.peak_memory_bytes);
        }
    }

    // 3. Log-log O(N) scaling + phase profiling (30 reps on open grids 16..512).
    std::ofstream prof_out(profiling_csv, std::ios::trunc);
    prof_out << "algorithm,size,free_cells,coarse_build_ms,tree_or_init_ms,local_search_ms,path_trace_ms,verify_ms,total_plan_ms\n";
    for (int sz : {16, 32, 64, 128, 256, 512}) {
        Grid g(sz, sz, 0);
        std::vector<double> t_tot, t_c, t_tr, t_p, t_v;
        StcResult last;
        for (int r = 0; r < 30; ++r) {
            last = run_stc(g, Cell{0, 0});
            t_tot.push_back(last.coverage.runtime_ms);
            t_c.push_back(last.stats.profile.coarse_build_ms);
            t_tr.push_back(last.stats.profile.tree_build_ms);
            t_p.push_back(last.stats.profile.path_trace_ms);
            t_v.push_back(last.stats.profile.verify_ms);
        }
        const TimingSummary ts = summarize_ms(t_tot);
        last.coverage.runtime_ms = ts.median;
        CoverageMetrics m = evaluate_coverage(g, Cell{0, 0}, last.coverage);
        append_metrics_csv_row(scaling_csv, "open_" + std::to_string(sz), "scaling_open", 0, m);

        prof_out << "STC-DFS," << sz << ',' << m.free_cells << ','
                 << std::fixed << std::setprecision(6)
                 << summarize_ms(t_c).median << ','
                 << summarize_ms(t_tr).median << ','
                 << 0.0 << ','
                 << summarize_ms(t_p).median << ','
                 << summarize_ms(t_v).median << ','
                 << ts.median << '\n';

        if (sz <= 128) {
            StcOptOptions ocfg;
            ocfg.max_passes = (sz >= 128) ? 10 : 50;
            StcOptResult ol = run_stc_opt(g, Cell{0, 0}, ocfg);
            prof_out << "STC-Opt," << sz << ',' << m.free_cells << ','
                     << std::fixed << std::setprecision(6)
                     << ol.opt.profile.coarse_build_ms << ','
                     << ol.opt.profile.init_search_ms << ','
                     << ol.opt.profile.local_search_ms << ','
                     << ol.opt.profile.path_trace_ms << ','
                     << 0.0 << ','
                     << ol.coverage.runtime_ms << '\n';
        }
        std::cout << "[Scale] " << sz << "x" << sz << " N=" << m.free_cells
                  << " median=" << std::fixed << std::setprecision(4) << ts.median
                  << " ms (IQR=" << ts.iqr << " ms)\n";
    }

    // 4. Ablation & parameter sensitivity on separate TUNING seed (seed = 7) — never mixed with report seeds.
    std::ofstream abl_out(ablation_csv, std::ios::trunc);
    abl_out << "experiment,map_name,setting,turns,path_length,energy_tp05,energy_tp1,energy_tp2,swaps_accepted,passes_run,runtime_ms\n";
    const std::vector<MapSpec> tune_maps = {
        {"tune_open_room_64", "room", "tuning_seed7", generate_open_room(64, 64, 8, 7), 7, Cell{0, 0}, false},
        {"tune_multi_room_64", "multi_room", "tuning_seed7", generate_multi_room(64, 64, 2, 2, 7), 7, Cell{0, 0}, false},
        {"tune_maze_64", "maze", "tuning_seed7", generate_maze_map(64, 64, 2, 0.30, 7), 7, Cell{0, 0}, false}
    };
    for (const auto& tm : tune_maps) {
        const Cell st = find_largest_free_mega_start(tm.grid);
        for (int mp : {0, 1, 2, 5, 10, 50}) {
            StcOptOptions cfg;
            cfg.max_passes = mp;
            cfg.try_multi_init = true;
            StcOptResult r = run_stc_opt(tm.grid, st, cfg);
            const size_t len = r.coverage.path.size() - 1;
            const double t = static_cast<double>(r.stats.formula_turns);
            abl_out << "max_passes," << tm.name << ',' << mp << ',' << r.stats.formula_turns << ',' << len << ','
                    << (len + 0.5 * t) << ',' << (len + 1.0 * t) << ',' << (len + 2.0 * t) << ','
                    << r.opt.swaps_accepted << ',' << r.opt.passes_run << ','
                    << std::fixed << std::setprecision(4) << r.coverage.runtime_ms << '\n';
        }
        // Single-init vs multi-init ablation
        for (bool multi : {false, true}) {
            StcOptOptions cfg;
            cfg.max_passes = 50;
            cfg.try_multi_init = multi;
            cfg.base_strategy = StcTreeStrategy::DFS;
            StcOptResult r = run_stc_opt(tm.grid, st, cfg);
            const size_t len = r.coverage.path.size() - 1;
            const double t = static_cast<double>(r.stats.formula_turns);
            abl_out << "init_mode," << tm.name << ',' << (multi ? "multi_init" : "dfs_only") << ','
                    << r.stats.formula_turns << ',' << len << ','
                    << (len + 0.5 * t) << ',' << (len + 1.0 * t) << ',' << (len + 2.0 * t) << ','
                    << r.opt.swaps_accepted << ',' << r.opt.passes_run << ','
                    << std::fixed << std::setprecision(4) << r.coverage.runtime_ms << '\n';
        }
        // CCW vs CW invariance check
        for (StcOrder ord : {StcOrder::CCW, StcOrder::CW}) {
            StcResult r = run_stc(tm.grid, st, StcOptions{ord, StcTreeStrategy::DFS, true, 0});
            const size_t len = r.coverage.path.size() - 1;
            const double t = static_cast<double>(r.stats.formula_turns);
            abl_out << "order," << tm.name << ',' << (ord == StcOrder::CCW ? "CCW" : "CW") << ','
                    << r.stats.formula_turns << ',' << len << ','
                    << (len + 0.5 * t) << ',' << (len + 1.0 * t) << ',' << (len + 2.0 * t) << ','
                    << 0 << ',' << 0 << ','
                    << std::fixed << std::setprecision(4) << r.coverage.runtime_ms << '\n';
        }
    }

    // 5. Exact optimality gap on small instances (branch-and-bound proven global OPT).
    std::ofstream gap_out(gap_csv, std::ios::trunc);
    gap_out << "instance,mega_nodes,proven_optimal,trees_explored,opt_turns,dfs_turns,bfs_turns,hbias_turns,straight_turns,stc_opt_turns,gap_dfs_pct,gap_bfs_pct,gap_stc_opt_pct\n";

    std::vector<std::pair<std::string, Grid>> small_instances;
    small_instances.push_back({"open_2x2", Grid(4, 4, 0)});
    small_instances.push_back({"open_2x3", Grid(4, 6, 0)});
    small_instances.push_back({"open_3x3", Grid(6, 6, 0)});
    small_instances.push_back({"obs_3x3_center", Grid::from_ascii({
        "......",
        "......",
        "..##..",
        "..##..",
        "......",
        "......"
    })});
    small_instances.push_back({"open_3x4", Grid(6, 8, 0)});
    small_instances.push_back({"obs_4x4_two_pillars", Grid::from_ascii({
        "........",
        "........",
        "..##....",
        "..##....",
        "....##..",
        "....##..",
        "........",
        "........"
    })});
    small_instances.push_back({"obs_4x4_u_room", Grid::from_ascii({
        "........",
        "........",
        "..####..",
        "..####..",
        "........",
        "........",
        "........",
        "........"
    })});
    small_instances.push_back({"open_4x4", Grid(8, 8, 0)});

    for (const auto& [name, g] : small_instances) {
        const Cell st = find_largest_free_mega_start(g);
        bool proven = false;
        size_t explored = 0;
        const size_t opt_val = solve_exact_min_turns_stc(g, st, &explored, &proven, 8000000);
        const auto dfs = run_stc(g, st, StcOptions{StcOrder::CCW, StcTreeStrategy::DFS, true, 0});
        const auto bfs = run_stc(g, st, StcOptions{StcOrder::CCW, StcTreeStrategy::BFS, true, 0});
        const auto hb  = run_stc(g, st, StcOptions{StcOrder::CCW, StcTreeStrategy::HORIZONTAL_BIAS, true, 0});
        const auto str = run_stc(g, st, StcOptions{StcOrder::CCW, StcTreeStrategy::AUTO_STRAIGHT, true, 0});
        const auto sopt = run_stc_opt(g, st);

        auto gap_pct = [opt_val](size_t v) {
            return (opt_val > 0) ? (100.0 * static_cast<double>(v - opt_val) / static_cast<double>(opt_val)) : 0.0;
        };
        gap_out << name << ',' << dfs.stats.visited_mega_cells << ',' << (proven ? 1 : 0) << ','
                << explored << ',' << opt_val << ','
                << dfs.stats.formula_turns << ',' << bfs.stats.formula_turns << ','
                << hb.stats.formula_turns << ',' << str.stats.formula_turns << ','
                << sopt.stats.formula_turns << ','
                << std::fixed << std::setprecision(2)
                << gap_pct(dfs.stats.formula_turns) << ','
                << gap_pct(bfs.stats.formula_turns) << ','
                << gap_pct(sopt.stats.formula_turns) << '\n';
        std::cout << "[Gap] " << name << " (V=" << dfs.stats.visited_mega_cells
                  << ", OPT=" << opt_val << (proven ? "" : "*") << ")"
                  << " DFS=" << dfs.stats.formula_turns
                  << " BFS=" << bfs.stats.formula_turns
                  << " STC-Opt=" << sopt.stats.formula_turns
                  << " gap_opt=" << std::fixed << std::setprecision(2) << gap_pct(sopt.stats.formula_turns) << "%\n";
    }

    // 6. Export real C++ paths for visual figures.
    dump_demo_json(demo_json, demo_maps);
    std::cout << "All CSVs & demo JSON saved to: " << out_dir << "/\n";
    return 0;
}
