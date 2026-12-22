#include "ccpp/metrics.h"

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <vector>

namespace ccpp {

namespace {

int step_direction(const Cell& a, const Cell& b) noexcept {
    const int dr = b.r - a.r;
    const int dc = b.c - a.c;
    if (dr == -1 && dc == 0) return DIR_N;
    if (dr == 0 && dc == 1) return DIR_E;
    if (dr == 1 && dc == 0) return DIR_S;
    if (dr == 0 && dc == -1) return DIR_W;
    return -1;
}

} // namespace

size_t count_turns(const std::vector<Cell>& path, bool closed_tour, size_t* uturns) {
    size_t turns = 0;
    size_t local_uturns = 0;
    if (path.size() < 2) {
        if (uturns) *uturns = 0;
        return 0;
    }

    int first_dir = -1;
    int prev_dir = -1;
    for (size_t i = 1; i < path.size(); ++i) {
        const int d = step_direction(path[i - 1], path[i]);
        if (d < 0) {
            continue;
        }
        if (first_dir < 0) {
            first_dir = d;
        }
        if (prev_dir >= 0 && d != prev_dir) {
            ++turns;
            if (((d - prev_dir + 4) % 4) == 2) {
                ++local_uturns;
            }
        }
        prev_dir = d;
    }

    if (closed_tour && first_dir >= 0 && prev_dir >= 0 && first_dir != prev_dir) {
        ++turns;
        if (((first_dir - prev_dir + 4) % 4) == 2) {
            ++local_uturns;
        }
    }

    if (uturns) {
        *uturns = local_uturns;
    }
    return turns;
}

CoverageMetrics evaluate_coverage(const Grid& grid, const Cell& start, const CoverageResult& result,
                                  double turn_penalty) {
    CoverageMetrics m;
    m.algorithm = result.algorithm;
    m.rows = grid.rows();
    m.cols = grid.cols();
    m.free_cells = grid.free_count();
    m.reachable_free_cells = grid.reachable_free_count(start);
    m.runtime_ms = result.runtime_ms;
    m.nodes_expanded = result.nodes_expanded;
    m.peak_memory_bytes = result.peak_memory_bytes;

    if (result.path.empty()) {
        return m;
    }

    m.path_length = result.path.size() - 1;
    m.is_closed_tour = (m.path_length > 0 && result.path.front() == result.path.back());

    std::vector<uint32_t> visits(grid.cell_count(), 0);
    size_t valid_free_visits = 0;

    for (size_t i = 0; i < result.path.size(); ++i) {
        const Cell& cur = result.path[i];
        if (!grid.is_free(cur)) {
            ++m.invalid_moves;
            continue;
        }
        if (i > 0) {
            const int manhattan = std::abs(cur.r - result.path[i - 1].r) + std::abs(cur.c - result.path[i - 1].c);
            if (manhattan != 1) {
                ++m.invalid_moves;
            }
        }
        const size_t idx = grid.index(cur);
        // For a closed tour, returning to path.front() on the final step closes the cycle
        // and should not count as an interior revisit overlap when checking single-visit STC.
        if (i == result.path.size() - 1 && m.is_closed_tour) {
            continue;
        }
        if (visits[idx] == 0) {
            ++m.covered_cells;
        }
        ++visits[idx];
        ++valid_free_visits;
    }

    m.overlap_visits = (valid_free_visits > m.covered_cells) ? (valid_free_visits - m.covered_cells) : 0;
    m.coverage_pct = (m.free_cells > 0)
                         ? (100.0 * static_cast<double>(m.covered_cells) / static_cast<double>(m.free_cells))
                         : 0.0;
    m.reachable_coverage_pct =
        (m.reachable_free_cells > 0)
            ? (100.0 * static_cast<double>(m.covered_cells) / static_cast<double>(m.reachable_free_cells))
            : 0.0;
    m.overlap_pct = (m.covered_cells > 0)
                        ? (100.0 * static_cast<double>(m.overlap_visits) / static_cast<double>(m.covered_cells))
                        : 0.0;

    m.turn_count = count_turns(result.path, m.is_closed_tour, &m.uturn_count);
    m.energy_cost = static_cast<double>(m.path_length) + turn_penalty * static_cast<double>(m.turn_count);
    return m;
}

void write_metrics_csv_header(const std::string& filepath) {
    std::ofstream out(filepath, std::ios::trunc);
    if (!out) {
        throw std::runtime_error("Failed to open CSV for writing: " + filepath);
    }
    out << "map_name,map_type,seed,algorithm,rows,cols,free_cells,reachable_free_cells,"
           "covered_cells,coverage_pct,reachable_coverage_pct,path_length,turn_count,"
           "uturn_count,overlap_visits,overlap_pct,energy_cost,invalid_moves,runtime_ms,"
           "nodes_expanded,peak_memory_bytes,is_closed_tour\n";
}

void append_metrics_csv_row(const std::string& filepath, const std::string& map_name,
                            const std::string& map_type, uint32_t seed,
                            const CoverageMetrics& m) {
    std::ofstream out(filepath, std::ios::app);
    if (!out) {
        throw std::runtime_error("Failed to append CSV row to: " + filepath);
    }
    out << map_name << ','
        << map_type << ','
        << seed << ','
        << m.algorithm << ','
        << m.rows << ','
        << m.cols << ','
        << m.free_cells << ','
        << m.reachable_free_cells << ','
        << m.covered_cells << ','
        << std::fixed << std::setprecision(4) << m.coverage_pct << ','
        << std::fixed << std::setprecision(4) << m.reachable_coverage_pct << ','
        << m.path_length << ','
        << m.turn_count << ','
        << m.uturn_count << ','
        << m.overlap_visits << ','
        << std::fixed << std::setprecision(4) << m.overlap_pct << ','
        << std::fixed << std::setprecision(2) << m.energy_cost << ','
        << m.invalid_moves << ','
        << std::fixed << std::setprecision(6) << m.runtime_ms << ','
        << m.nodes_expanded << ','
        << m.peak_memory_bytes << ','
        << (m.is_closed_tour ? 1 : 0) << '\n';
}

} // namespace ccpp
