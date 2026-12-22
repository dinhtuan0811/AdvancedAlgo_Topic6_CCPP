#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ccpp {

enum class StcOrder {
    CCW, // Tree on the robot's left
    CW   // Tree on the robot's right
};

enum class StcTreeStrategy {
    DFS,             // Classic iterative DFS spanning tree (N, E, S, W order)
    BFS,             // Breadth-first spanning tree
    HORIZONTAL_BIAS, // Prefer E/W edges to form long horizontal corridors
    VERTICAL_BIAS,   // Prefer N/S edges to form long vertical corridors
    AUTO_STRAIGHT    // Prefer continuing straight in parent's edge direction
};

struct StcOptions {
    StcOrder order = StcOrder::CCW;
    StcTreeStrategy tree_strategy = StcTreeStrategy::DFS;
    bool return_to_start = true;
    uint32_t tie_break_seed = 0; // 0 = deterministic fixed order
};

struct StcProfile {
    double coarse_build_ms = 0.0;
    double tree_build_ms = 0.0;
    double path_trace_ms = 0.0;
    double verify_ms = 0.0;
};

struct StcStats {
    int mega_rows = 0;
    int mega_cols = 0;
    size_t total_mega_cells = 0;
    size_t free_mega_cells = 0;
    size_t partial_mega_cells = 0;
    size_t full_obstacle_mega_cells = 0;
    size_t visited_mega_cells = 0;
    size_t disconnected_free_mega_cells = 0;
    size_t omitted_free_in_partial = 0;      // Includes odd-row/col boundary strip free cells
    size_t omitted_free_in_disconnected = 0; // Free cells in unreachable free mega-cells
    size_t tree_edges = 0;
    size_t straight_pass_nodes = 0;          // Degree-2 collinear (0 local turns)
    size_t bend_nodes = 0;                   // Degree-2 orthogonal (2 local turns)
    size_t leaf_nodes = 0;                   // Degree-1 (2 local turns)
    size_t t_junction_nodes = 0;             // Degree-3 (2 local turns)
    size_t cross_nodes = 0;                  // Degree-4 (4 local turns)
    size_t formula_turns = 0;                // Exact closed-tour turns from degree-mask theorem
    bool verified_single_visit = false;
    StcProfile profile;
};

struct StcResult {
    CoverageResult coverage;
    StcStats stats;
};

// Shared 2x2 coarse-grid representation used by both classic STC and STC optimization.
struct CoarseGrid {
    int mega_rows = 0;
    int mega_cols = 0;
    std::vector<uint8_t> mega_free;  // 1 iff all 4 sub-cells are free
    std::vector<uint8_t> reachable;  // 1 iff free mega-cell is reachable from start mega-cell
    std::vector<uint8_t> tree_adj;   // 4-bit direction mask (kDirBit[d]) of spanning tree edges
    int start_mr = -1;
    int start_mc = -1;
    size_t nodes_expanded = 0;

    int index(int mr, int mc) const noexcept { return mr * mega_cols + mc; }
    size_t cell_count() const noexcept { return mega_free.size(); }
    bool in_bounds(int mr, int mc) const noexcept {
        return mr >= 0 && mr < mega_rows && mc >= 0 && mc < mega_cols;
    }
    bool is_free(int mr, int mc) const noexcept {
        return in_bounds(mr, mc) && mega_free[static_cast<size_t>(index(mr, mc))] != 0;
    }
};

// Exact local turn contribution of a mega-cell with 4-bit spanning-tree adjacency mask (N,E,S,W).
// Works identically for both CCW and CW closed Hamiltonian tours:
//   Turns(M) = [N == W] + [W == S] + [S == E] + [E == N].
inline int mega_local_turns(uint8_t mask) noexcept {
    const int n = (mask & kDirBit[DIR_N]) ? 1 : 0;
    const int e = (mask & kDirBit[DIR_E]) ? 1 : 0;
    const int s = (mask & kDirBit[DIR_S]) ? 1 : 0;
    const int w = (mask & kDirBit[DIR_W]) ? 1 : 0;
    return (n == w) + (w == s) + (s == e) + (e == n);
}

// Build coarse 2x2 mega-cell decomposition and classify free/partial/obstacle mega-cells.
CoarseGrid build_coarse_grid(const Grid& grid, const Cell& start, StcStats& stats);

// Build a spanning tree over reachable free mega-cells into cg.tree_adj.
// Returns number of visited mega-cells.
size_t build_spanning_tree(CoarseGrid& cg, StcTreeStrategy strategy, uint32_t tie_break_seed = 0);

// Sum exact closed-tour turns over all reachable mega-cells in cg.tree_adj.
size_t compute_formula_turns(const CoarseGrid& cg, StcStats* out_stats = nullptr);

// Trace the O(N) closed or open Hamiltonian cycle hugging cg.tree_adj starting at `start`.
std::vector<Cell> trace_stc_path(const CoarseGrid& cg, const Cell& start,
                                 StcOrder order, bool return_to_start);

// Run classic offline Spanning Tree Coverage (Gabriely & Rimon, 2001).
StcResult run_stc(const Grid& grid, const Cell& start, const StcOptions& options = {});

// Convenience wrapper matching the common CoverageResult signature.
CoverageResult plan_stc(const Grid& grid, const Cell& start, const StcOptions& options = {});

std::string to_string(StcTreeStrategy strategy);

} // namespace ccpp
