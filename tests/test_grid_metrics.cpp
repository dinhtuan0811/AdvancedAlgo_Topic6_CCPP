#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

using namespace ccpp;

static void test_grid_basics() {
    Grid g = Grid::from_ascii({
        "....",
        ".##.",
        "...."
    });
    assert(g.rows() == 3 && g.cols() == 4);
    assert(g.free_count() == 10);
    assert(g.is_free(0, 0));
    assert(g.is_obstacle(1, 1));
    assert(g.is_obstacle(-1, 0));
    assert(g.reachable_free_count(Cell{0, 0}) == 10);

    auto nb = g.neighbors4(Cell{0, 1});
    assert(nb.size() == 2); // (0,0) and (0,2); (1,1) is blocked
}

static void test_disconnected_reachability() {
    Grid g = Grid::from_ascii({
        "..#..",
        "..#..",
        "#####",
        "....."
    });
    assert(g.free_count() == 13);
    assert(g.reachable_free_count(Cell{0, 0}) == 4);
    assert(g.reachable_free_count(Cell{3, 0}) == 5);
}

static void test_metrics_exact_tour() {
    Grid g(2, 2, 0);
    CoverageResult res;
    res.algorithm = "Manual";
    res.path = {Cell{0, 0}, Cell{1, 0}, Cell{1, 1}, Cell{0, 1}, Cell{0, 0}};
    res.success = true;

    CoverageMetrics m = evaluate_coverage(g, Cell{0, 0}, res);
    assert(m.invalid_moves == 0);
    assert(m.is_closed_tour);
    assert(m.covered_cells == 4);
    assert(std::abs(m.coverage_pct - 100.0) < 1e-9);
    assert(m.path_length == 4);
    assert(m.overlap_visits == 0);
    assert(m.turn_count == 4);
    assert(m.uturn_count == 0);
}

static void test_metrics_detects_overlap_and_invalid() {
    Grid g = Grid::from_ascii({
        "...",
        ".#.",
        "..."
    });
    CoverageResult res;
    res.algorithm = "Bad";
    // Jumps diagonally from (0,0) -> (1,1) [blocked + non-4-adjacent], revisits (0,0)
    res.path = {Cell{0, 0}, Cell{0, 1}, Cell{0, 0}, Cell{1, 1}};
    CoverageMetrics m = evaluate_coverage(g, Cell{0, 0}, res);
    assert(m.invalid_moves == 1);
    assert(m.overlap_visits == 1);
    assert(m.uturn_count == 1);
    assert(!m.is_closed_tour);
}

static void test_map_generators_deterministic() {
    Grid r1 = generate_open_room(32, 32, 5, 123);
    Grid r2 = generate_open_room(32, 32, 5, 123);
    assert(r1.to_ascii() == r2.to_ascii());

    Grid m1 = generate_maze_map(32, 32, 2, 0.2, 77);
    Grid m2 = generate_maze_map(32, 32, 2, 0.2, 77);
    assert(m1.to_ascii() == m2.to_ascii());
    assert(m1.free_count() > 0 && m1.free_count() < m1.cell_count());
}

int main() {
    test_grid_basics();
    test_disconnected_reachability();
    test_metrics_exact_tour();
    test_metrics_detects_overlap_and_invalid();
    test_map_generators_deterministic();
    std::cout << "[PASS] test_grid_metrics\n";
    return 0;
}
