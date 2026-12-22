// Try one algorithm on one map: is the path valid, how good is it, which cells are missed?
//
//   ./build/demo stc maps/dev/maze-32-32-4.map
#include "ccpp/planners.h"

#include <exception>
#include <iostream>

using namespace ccpp;

int main(int argc, char** argv) {
    const PlannerInfo* planner = argc == 3 ? find_planner(argv[1]) : nullptr;
    if (!planner) {
        std::cerr << "usage: demo ALGORITHM MAP_FILE, algorithms:";
        for (const PlannerInfo& p : all_planners()) std::cerr << ' ' << p.name;
        std::cerr << '\n';
        return 2;
    }
    try {
        const Grid grid = Grid::load_movingai_map(argv[2]);
        const Cell start = find_largest_free_mega_start(grid); // STC needs a free 2x2 block
        const CoverageResult result = planner->fn(grid, start);
        if (!result.success) {
            std::cout << planner->name << ": " << result.note << '\n';
            return 1;
        }
        const CoverageMetrics m = evaluate_coverage(grid, start, result);
        if (m.invalid_moves > 0 || result.path.empty() || result.path.front() != start) {
            std::cout << "INVALID PATH: " << m.invalid_moves << " invalid moves, or wrong first cell\n";
            return 1;
        }

        // '@' = obstacle, '.' = covered, 'x' = missed, ' ' = cannot be reached from the start
        std::vector<char> covered(grid.cell_count(), 0);
        for (const Cell& c : result.path) covered[grid.index(c)] = 1;
        const auto reachable = grid.reachable_mask(start);
        for (int r = 0; r < grid.rows(); ++r) {
            for (int c = 0; c < grid.cols(); ++c) {
                const size_t i = grid.index(r, c);
                std::cout << (!grid.is_free(r, c) ? '@' : covered[i] ? '.' : reachable[i] ? 'x' : ' ');
            }
            std::cout << '\n';
        }
        const size_t turns = m.turn_count + m.uturn_count; // 90 degrees = 1, U-turn = 2
        std::cout << "coverage " << m.reachable_coverage_pct << " %  (missed "
                  << m.reachable_free_cells - m.covered_cells << " of " << m.reachable_free_cells
                  << " reachable cells)\nsteps    " << m.path_length << "\nturns    " << turns
                  << "  (U-turn = 2)\noverlap  " << m.overlap_pct << " %\ntime     "
                  << m.path_length + 2 * turns << "  (steps + 2 x turns)\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
