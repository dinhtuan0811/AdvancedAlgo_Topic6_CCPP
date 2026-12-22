#include "ccpp/stc.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <queue>
#include <random>

namespace ccpp {

namespace {

int popcount4(uint8_t mask) noexcept {
    int cnt = 0;
    for (int d = 0; d < 4; ++d) {
        if (mask & kDirBit[d]) ++cnt;
    }
    return cnt;
}

std::array<int, 4> ordered_dirs(StcTreeStrategy strategy, int incoming_dir) {
    switch (strategy) {
        case StcTreeStrategy::HORIZONTAL_BIAS:
            return {DIR_E, DIR_W, DIR_S, DIR_N};
        case StcTreeStrategy::VERTICAL_BIAS:
            return {DIR_S, DIR_N, DIR_E, DIR_W};
        case StcTreeStrategy::AUTO_STRAIGHT:
            if (incoming_dir >= 0) {
                const int left = (incoming_dir + 3) % 4;
                const int right = (incoming_dir + 1) % 4;
                const int back = (incoming_dir + 2) % 4;
                return {incoming_dir, right, left, back};
            }
            return {DIR_E, DIR_S, DIR_W, DIR_N};
        case StcTreeStrategy::BFS:
        case StcTreeStrategy::DFS:
        default:
            return {DIR_N, DIR_E, DIR_S, DIR_W};
    }
}

bool verify_exact_single_visit(const CoarseGrid& cg, const std::vector<Cell>& path, bool closed) {
    size_t visited_mega = 0;
    for (size_t i = 0; i < cg.reachable.size(); ++i) {
        if (cg.reachable[i]) ++visited_mega;
    }
    const size_t expected_unique = visited_mega * 4;
    if (expected_unique == 0 || path.empty()) {
        return false;
    }
    if (closed && path.front() != path.back()) {
        return false;
    }
    const size_t check_len = closed ? (path.size() - 1) : path.size();
    if (check_len != expected_unique) {
        return false;
    }

    const int fine_cols = cg.mega_cols * 2;
    std::vector<uint8_t> seen(static_cast<size_t>(cg.mega_rows * 2) * static_cast<size_t>(fine_cols), 0);
    for (size_t i = 0; i < check_len; ++i) {
        const Cell& cur = path[i];
        const int mr = cur.r / 2;
        const int mc = cur.c / 2;
        if (!cg.in_bounds(mr, mc) || !cg.reachable[static_cast<size_t>(cg.index(mr, mc))]) {
            return false;
        }
        const size_t fidx = static_cast<size_t>(cur.r) * static_cast<size_t>(fine_cols) + static_cast<size_t>(cur.c);
        if (seen[fidx]) {
            return false;
        }
        seen[fidx] = 1;
        if (i > 0) {
            const int dist = std::abs(cur.r - path[i - 1].r) + std::abs(cur.c - path[i - 1].c);
            if (dist != 1) {
                return false;
            }
        }
    }
    return true;
}

} // namespace

std::string to_string(StcTreeStrategy strategy) {
    switch (strategy) {
        case StcTreeStrategy::DFS: return "DFS";
        case StcTreeStrategy::BFS: return "BFS";
        case StcTreeStrategy::HORIZONTAL_BIAS: return "H-Bias";
        case StcTreeStrategy::VERTICAL_BIAS: return "V-Bias";
        case StcTreeStrategy::AUTO_STRAIGHT: return "Straight";
    }
    return "DFS";
}

CoarseGrid build_coarse_grid(const Grid& grid, const Cell& start, StcStats& stats) {
    stats = StcStats{};
    CoarseGrid cg;
    cg.mega_rows = grid.rows() / 2;
    cg.mega_cols = grid.cols() / 2;
    const size_t total = static_cast<size_t>(cg.mega_rows) * static_cast<size_t>(cg.mega_cols);
    cg.mega_free.assign(total, 0);
    cg.reachable.assign(total, 0);
    cg.tree_adj.assign(total, 0);

    stats.mega_rows = cg.mega_rows;
    stats.mega_cols = cg.mega_cols;
    stats.total_mega_cells = total;

    for (int mr = 0; mr < cg.mega_rows; ++mr) {
        for (int mc = 0; mc < cg.mega_cols; ++mc) {
            int free_sub = 0;
            for (int dr = 0; dr < 2; ++dr) {
                for (int dc = 0; dc < 2; ++dc) {
                    if (grid.is_free(mr * 2 + dr, mc * 2 + dc)) {
                        ++free_sub;
                    }
                }
            }
            if (free_sub == 4) {
                cg.mega_free[static_cast<size_t>(cg.index(mr, mc))] = 1;
                ++stats.free_mega_cells;
            } else if (free_sub == 0) {
                ++stats.full_obstacle_mega_cells;
            } else {
                ++stats.partial_mega_cells;
                stats.omitted_free_in_partial += static_cast<size_t>(free_sub);
            }
        }
    }

    // Account for free cells in an odd bottom row or odd right column that don't form a 2x2 mega-cell.
    if (grid.rows() % 2 == 1) {
        const int r = grid.rows() - 1;
        for (int c = 0; c < grid.cols(); ++c) {
            if (grid.is_free(r, c)) {
                ++stats.omitted_free_in_partial;
            }
        }
    }
    if (grid.cols() % 2 == 1) {
        const int c = grid.cols() - 1;
        const int max_r = grid.rows() - (grid.rows() % 2);
        for (int r = 0; r < max_r; ++r) {
            if (grid.is_free(r, c)) {
                ++stats.omitted_free_in_partial;
            }
        }
    }

    if (grid.in_bounds(start)) {
        const int smr = start.r / 2;
        const int smc = start.c / 2;
        if (cg.in_bounds(smr, smc)) {
            cg.start_mr = smr;
            cg.start_mc = smc;
        }
    }
    return cg;
}

size_t build_spanning_tree(CoarseGrid& cg, StcTreeStrategy strategy, uint32_t tie_break_seed) {
    cg.reachable.assign(cg.cell_count(), 0);
    cg.tree_adj.assign(cg.cell_count(), 0);
    cg.nodes_expanded = 0;

    if (!cg.is_free(cg.start_mr, cg.start_mc)) {
        return 0;
    }

    const bool use_rng = (tie_break_seed != 0);
    std::mt19937 rng(tie_break_seed);
    size_t visited = 0;

    auto add_tree_edge = [&](int mr, int mc, int dir, int nmr, int nmc) {
        const size_t u = static_cast<size_t>(cg.index(mr, mc));
        const size_t v = static_cast<size_t>(cg.index(nmr, nmc));
        cg.tree_adj[u] |= kDirBit[dir];
        cg.tree_adj[v] |= kDirBit[opposite_dir(static_cast<Direction>(dir))];
    };

    if (strategy == StcTreeStrategy::BFS) {
        std::queue<Cell> q;
        cg.reachable[static_cast<size_t>(cg.index(cg.start_mr, cg.start_mc))] = 1;
        q.push(Cell{cg.start_mr, cg.start_mc});
        ++visited;
        while (!q.empty()) {
            const Cell cur = q.front();
            q.pop();
            ++cg.nodes_expanded;
            auto dirs = ordered_dirs(strategy, -1);
            if (use_rng) std::shuffle(dirs.begin(), dirs.end(), rng);
            for (int d : dirs) {
                const int nmr = cur.r + kDr[d];
                const int nmc = cur.c + kDc[d];
                if (!cg.is_free(nmr, nmc)) continue;
                const size_t v = static_cast<size_t>(cg.index(nmr, nmc));
                if (cg.reachable[v]) continue;
                cg.reachable[v] = 1;
                add_tree_edge(cur.r, cur.c, d, nmr, nmc);
                q.push(Cell{nmr, nmc});
                ++visited;
            }
        }
        return visited;
    }

    // Iterative DFS with explicit frame holding incoming direction (for AUTO_STRAIGHT).
    struct Frame {
        int mr;
        int mc;
        int incoming_dir;
        int next_idx;
        std::array<int, 4> dirs;
    };

    auto make_frame = [&](int mr, int mc, int in_dir) {
        auto dirs = ordered_dirs(strategy, in_dir);
        if (use_rng) {
            if (strategy == StcTreeStrategy::AUTO_STRAIGHT && in_dir >= 0) {
                // Keep straight-ahead direction first; randomize tie-breaks among turns.
                std::shuffle(dirs.begin() + 1, dirs.end(), rng);
            } else {
                std::shuffle(dirs.begin(), dirs.end(), rng);
            }
        }
        return Frame{mr, mc, in_dir, 0, dirs};
    };

    std::vector<Frame> st;
    st.reserve(cg.cell_count());
    cg.reachable[static_cast<size_t>(cg.index(cg.start_mr, cg.start_mc))] = 1;
    st.push_back(make_frame(cg.start_mr, cg.start_mc, -1));
    ++visited;
    ++cg.nodes_expanded;

    while (!st.empty()) {
        Frame& top = st.back();
        bool descended = false;
        while (top.next_idx < 4) {
            const int d = top.dirs[static_cast<size_t>(top.next_idx++)];
            const int nmr = top.mr + kDr[d];
            const int nmc = top.mc + kDc[d];
            if (!cg.is_free(nmr, nmc)) continue;
            const size_t v = static_cast<size_t>(cg.index(nmr, nmc));
            if (cg.reachable[v]) continue;
            cg.reachable[v] = 1;
            add_tree_edge(top.mr, top.mc, d, nmr, nmc);
            st.push_back(make_frame(nmr, nmc, d));
            ++visited;
            ++cg.nodes_expanded;
            descended = true;
            break;
        }
        if (!descended) {
            st.pop_back();
        }
    }
    return visited;
}

size_t compute_formula_turns(const CoarseGrid& cg, StcStats* out_stats) {
    size_t total_turns = 0;
    size_t edge_sum = 0;
    size_t visited = 0;
    size_t straight_pass = 0;
    size_t bend = 0;
    size_t leaf = 0;
    size_t t_junc = 0;
    size_t cross = 0;

    for (size_t i = 0; i < cg.cell_count(); ++i) {
        if (!cg.reachable[i]) continue;
        ++visited;
        const uint8_t mask = cg.tree_adj[i];
        const int deg = popcount4(mask);
        edge_sum += static_cast<size_t>(deg);
        const int lt = mega_local_turns(mask);
        total_turns += static_cast<size_t>(lt);

        if (deg == 1) {
            ++leaf;
        } else if (deg == 2) {
            if (lt == 0) ++straight_pass;
            else ++bend;
        } else if (deg == 3) {
            ++t_junc;
        } else if (deg == 4) {
            ++cross;
        }
    }

    if (out_stats) {
        out_stats->visited_mega_cells = visited;
        out_stats->disconnected_free_mega_cells =
            (out_stats->free_mega_cells > visited) ? (out_stats->free_mega_cells - visited) : 0;
        out_stats->omitted_free_in_disconnected = out_stats->disconnected_free_mega_cells * 4;
        out_stats->tree_edges = edge_sum / 2;
        out_stats->straight_pass_nodes = straight_pass;
        out_stats->bend_nodes = bend;
        out_stats->leaf_nodes = leaf;
        out_stats->t_junction_nodes = t_junc;
        out_stats->cross_nodes = cross;
        out_stats->formula_turns = total_turns;
    }
    return total_turns;
}

std::vector<Cell> trace_stc_path(const CoarseGrid& cg, const Cell& start,
                                 StcOrder order, bool return_to_start) {
    size_t visited_mega = 0;
    for (uint8_t r : cg.reachable) {
        if (r) ++visited_mega;
    }
    if (visited_mega == 0) {
        return {};
    }

    const size_t total_subcells = visited_mega * 4;
    std::vector<Cell> path;
    path.reserve(total_subcells + (return_to_start ? 1 : 0));

    Cell cur = start;
    for (size_t step = 0; step < total_subcells; ++step) {
        path.push_back(cur);
        const int mr = cur.r / 2;
        const int mc = cur.c / 2;
        const int sr = cur.r & 1;
        const int sc = cur.c & 1;
        const uint8_t mask = cg.tree_adj[static_cast<size_t>(cg.index(mr, mc))];

        // Local sub-cell index: 0=NW(0,0), 1=NE(0,1), 2=SW(1,0), 3=SE(1,1)
        const int sub = (sr << 1) | sc;
        if (order == StcOrder::CCW) {
            switch (sub) {
                case 0: // NW: cross W if tree edge, else go SW
                    cur = (mask & kDirBit[DIR_W]) ? Cell{cur.r, cur.c - 1} : Cell{cur.r + 1, cur.c};
                    break;
                case 2: // SW: cross S if tree edge, else go SE
                    cur = (mask & kDirBit[DIR_S]) ? Cell{cur.r + 1, cur.c} : Cell{cur.r, cur.c + 1};
                    break;
                case 3: // SE: cross E if tree edge, else go NE
                    cur = (mask & kDirBit[DIR_E]) ? Cell{cur.r, cur.c + 1} : Cell{cur.r - 1, cur.c};
                    break;
                case 1: // NE: cross N if tree edge, else go NW
                    cur = (mask & kDirBit[DIR_N]) ? Cell{cur.r - 1, cur.c} : Cell{cur.r, cur.c - 1};
                    break;
            }
        } else {
            switch (sub) {
                case 0: // NW: cross N if tree edge, else go NE
                    cur = (mask & kDirBit[DIR_N]) ? Cell{cur.r - 1, cur.c} : Cell{cur.r, cur.c + 1};
                    break;
                case 1: // NE: cross E if tree edge, else go SE
                    cur = (mask & kDirBit[DIR_E]) ? Cell{cur.r, cur.c + 1} : Cell{cur.r + 1, cur.c};
                    break;
                case 3: // SE: cross S if tree edge, else go SW
                    cur = (mask & kDirBit[DIR_S]) ? Cell{cur.r + 1, cur.c} : Cell{cur.r, cur.c - 1};
                    break;
                case 2: // SW: cross W if tree edge, else go NW
                    cur = (mask & kDirBit[DIR_W]) ? Cell{cur.r, cur.c - 1} : Cell{cur.r - 1, cur.c};
                    break;
            }
        }
    }

    if (return_to_start && cur == start) {
        path.push_back(start);
    }
    return path;
}

StcResult run_stc(const Grid& grid, const Cell& start, const StcOptions& options) {
    StcResult res;
    res.coverage.algorithm = "STC-" + to_string(options.tree_strategy);

    const auto t0 = std::chrono::steady_clock::now();

    CoarseGrid cg = build_coarse_grid(grid, start, res.stats);
    const auto t1 = std::chrono::steady_clock::now();
    res.stats.profile.coarse_build_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (!grid.is_free(start)) {
        res.coverage.note = "start cell is out of bounds or blocked";
        return res;
    }
    if (!cg.is_free(cg.start_mr, cg.start_mc)) {
        res.coverage.note = "start 2x2 mega-cell is partially occupied or outside coarse grid";
        return res;
    }

    const size_t visited = build_spanning_tree(cg, options.tree_strategy, options.tie_break_seed);
    compute_formula_turns(cg, &res.stats);
    const auto t2 = std::chrono::steady_clock::now();
    res.stats.profile.tree_build_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();

    res.coverage.path = trace_stc_path(cg, start, options.order, options.return_to_start);
    const auto t3 = std::chrono::steady_clock::now();
    res.stats.profile.path_trace_ms = std::chrono::duration<double, std::milli>(t3 - t2).count();

    // Planning runtime excludes self-verification overhead.
    res.coverage.runtime_ms = std::chrono::duration<double, std::milli>(t3 - t0).count();
    res.coverage.nodes_expanded = cg.nodes_expanded;

    // Track workspace memory (coarse arrays + output path).
    res.coverage.peak_memory_bytes =
        cg.mega_free.capacity() * sizeof(uint8_t) +
        cg.reachable.capacity() * sizeof(uint8_t) +
        cg.tree_adj.capacity() * sizeof(uint8_t) +
        res.coverage.path.capacity() * sizeof(Cell);

    res.stats.verified_single_visit =
        verify_exact_single_visit(cg, res.coverage.path, options.return_to_start);
    const auto t4 = std::chrono::steady_clock::now();
    res.stats.profile.verify_ms = std::chrono::duration<double, std::milli>(t4 - t3).count();

    res.coverage.success = (visited > 0 && res.stats.verified_single_visit);
    if (!res.coverage.success) {
        res.coverage.note = "single-visit verification failed";
    }
    return res;
}

CoverageResult plan_stc(const Grid& grid, const Cell& start, const StcOptions& options) {
    return run_stc(grid, start, options).coverage;
}

} // namespace ccpp
