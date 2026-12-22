#include "ccpp/planners.h"

#include "ccpp/ba_star.h"
#include "ccpp/stc.h"
#include "ccpp/stc_opt.h"
#include "ccpp/wavefront.h"

namespace ccpp {

const std::vector<PlannerInfo>& all_planners() {
    static const std::vector<PlannerInfo> planners = {
        {"stc", [](const Grid& g, const Cell& s) { return plan_stc(g, s); }, false},
        {"stc_opt", [](const Grid& g, const Cell& s) { return plan_stc_opt(g, s); }, false},
        {"wavefront", plan_wavefront, true},
        {"ba_star", plan_ba_star, true},
        {"naive_dfs", plan_naive_dfs, true},
    };
    return planners;
}

const PlannerInfo* find_planner(const std::string& name) {
    for (const PlannerInfo& p : all_planners())
        if (p.name == name) return &p;
    return nullptr;
}

// Move to the first unvisited neighbour in N, E, S, W order; when stuck,
// step back along the DFS stack (every step back is a real move).
CoverageResult plan_naive_dfs(const Grid& grid, const Cell& start) {
    CoverageResult result;
    result.algorithm = "naive_dfs";
    if (!grid.is_free(start)) {
        result.note = "start cell is out of bounds or blocked";
        return result;
    }
    std::vector<Cell>& path = result.path;
    std::vector<char> visited(grid.cell_count(), 0);
    std::vector<Cell> stack{start};
    path.push_back(start);
    visited[grid.index(start)] = 1;
    size_t last_new = 0; // index in path of the last first-time visit

    while (!stack.empty()) {
        const Cell cur = stack.back();
        bool moved = false;
        for (int d = 0; d < 4; ++d) {
            const Cell next{cur.r + kDr[d], cur.c + kDc[d]};
            if (!grid.is_free(next) || visited[grid.index(next)]) continue;
            visited[grid.index(next)] = 1;
            stack.push_back(next);
            path.push_back(next);
            last_new = path.size() - 1;
            moved = true;
            break;
        }
        if (!moved) {
            stack.pop_back();
            if (!stack.empty()) path.push_back(stack.back());
        }
    }
    path.resize(last_new + 1); // drop the final walk back: it covers nothing new
    result.success = true;
    return result;
}

} // namespace ccpp
