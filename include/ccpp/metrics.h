#pragma once

#include "ccpp/grid.h"

#include <cstddef>
#include <string>
#include <vector>

namespace ccpp {

struct CoverageResult {
    std::string algorithm;
    std::vector<Cell> path;
    double runtime_ms = 0.0;
    size_t nodes_expanded = 0;
    size_t peak_memory_bytes = 0;
    bool success = false;
    std::string note;
};

struct CoverageMetrics {
    std::string algorithm;
    int rows = 0;
    int cols = 0;
    size_t free_cells = 0;
    size_t reachable_free_cells = 0;
    size_t covered_cells = 0;
    double coverage_pct = 0.0;
    double reachable_coverage_pct = 0.0;
    size_t path_length = 0;       // Number of unit moves (path.size() - 1)
    size_t turn_count = 0;        // Direction changes between consecutive moves
    size_t uturn_count = 0;       // 180-degree direction reversals
    size_t overlap_visits = 0;    // Extra visits to already-visited free cells
    double overlap_pct = 0.0;     // 100 * overlap_visits / covered_cells
    double energy_cost = 0.0;     // Proxy completion time / energy: path_length + turn_penalty * turn_count
    size_t invalid_moves = 0;     // Out-of-bounds, obstacle hits, or non-4-adjacent jumps
    double runtime_ms = 0.0;
    size_t nodes_expanded = 0;
    size_t peak_memory_bytes = 0;
    bool is_closed_tour = false;  // True if path.front() == path.back() and path_length > 0
};

// Evaluate any coverage planner's path against the standard Topic 6 metrics.
CoverageMetrics evaluate_coverage(const Grid& grid, const Cell& start, const CoverageResult& result,
                                  double turn_penalty = 1.0);

// Count direction changes (and optionally 180-degree reversals) in a 4-connected path.
// When closed_tour is true, also counts the wrap-around turn from last move to first move.
size_t count_turns(const std::vector<Cell>& path, bool closed_tour = false, size_t* uturns = nullptr);

// Append one metrics row to a CSV file (writes header if file doesn't exist / is empty).
void write_metrics_csv_header(const std::string& filepath);
void append_metrics_csv_row(const std::string& filepath, const std::string& map_name,
                            const std::string& map_type, uint32_t seed,
                            const CoverageMetrics& m);

} // namespace ccpp
