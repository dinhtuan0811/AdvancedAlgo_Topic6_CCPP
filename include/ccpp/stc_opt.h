#pragma once

#include "ccpp/stc.h"

#include <cstddef>
#include <cstdint>

namespace ccpp {

struct StcOptOptions {
    StcOrder order = StcOrder::CCW;
    bool return_to_start = true;
    int max_passes = 50;             // Max fundamental-cycle edge-swap passes
    bool try_multi_init = true;      // Pick best among DFS/BFS/H-Bias/V-Bias/AUTO_STRAIGHT
    StcTreeStrategy base_strategy = StcTreeStrategy::AUTO_STRAIGHT;
    uint32_t tie_break_seed = 0;
};

struct StcOptProfile {
    double coarse_build_ms = 0.0;
    double init_search_ms = 0.0;
    double local_search_ms = 0.0;
    double path_trace_ms = 0.0;
};

struct StcOptSummary {
    StcTreeStrategy chosen_init_strategy = StcTreeStrategy::AUTO_STRAIGHT;
    size_t initial_turns = 0;
    size_t final_turns = 0;
    size_t turns_saved = 0;
    double turn_reduction_pct = 0.0;
    int passes_run = 0;
    size_t swaps_evaluated = 0;
    size_t swaps_accepted = 0;
    StcOptProfile profile;
};

struct StcOptResult {
    CoverageResult coverage;
    StcStats stats;
    StcOptSummary opt;
};

// Optimize STC spanning tree to reduce turn count while preserving exact 100% single-visit
// coverage and identical path length (inspired by TMSTC*, Lu et al., RA-L 2023).
//
// Core mechanism:
//   1. Evaluate candidate biased spanning trees (H-Bias, V-Bias, Straight, DFS, BFS).
//   2. Run iterative fundamental-cycle edge-swap local search using the exact O(1)
//      local turn-delta theorem on 4-bit mega-cell adjacency masks.
StcOptResult run_stc_opt(const Grid& grid, const Cell& start, const StcOptOptions& options = {});

CoverageResult plan_stc_opt(const Grid& grid, const Cell& start, const StcOptOptions& options = {});

// Exact global minimum-turn spanning tree solver (branch-and-bound with union-find)
// for small coarse grids (<= ~24 free mega-cells) used to compute exact optimality gaps.
// Returns 0 if the instance exceeds node_limit or has no free mega-cell at start.
size_t solve_exact_min_turns_stc(const Grid& grid, const Cell& start,
                                 size_t* out_trees_explored = nullptr,
                                 bool* out_proven_optimal = nullptr,
                                 size_t node_limit = 5000000);

} // namespace ccpp
