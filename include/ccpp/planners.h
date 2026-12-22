// The list of all algorithms, and the rules they follow.
#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#include <string>
#include <vector>

namespace ccpp {

// Every algorithm is one function with this signature.
//   grid   : plan on its free cells only
//   start  : a free cell
//   returns: success = true and path = the cells visited, in order. The first one is start, each
//            next one is a free 4-neighbour of the previous one. Revisiting cells is allowed.
//            If it cannot plan from this start: success = false, an empty path, the reason in note.
//            The same input must always give the same path (fixed seed if anything is random).
// Steps, turns, coverage and overlap are counted by evaluate_coverage() (metrics.h) for everyone.
using PlannerFn = CoverageResult (*)(const Grid& grid, const Cell& start);

struct PlannerInfo {
    std::string name;
    PlannerFn fn;
    bool complete; // must cover every reachable cell, from any start (STC skips partial 2x2 blocks)
};

const std::vector<PlannerInfo>& all_planners();
const PlannerInfo* find_planner(const std::string& name); // nullptr if unknown

// Note of an algorithm that is not written yet; its tests are skipped.
inline const std::string kNotImplemented = "not implemented yet";

// Baseline: depth-first search that walks back when stuck. Covers everything, but wastefully.
CoverageResult plan_naive_dfs(const Grid& grid, const Cell& start);

} // namespace ccpp
