// The rules of planners.h, checked on every algorithm. One that is not written yet is skipped.
#include "ccpp/planners.h"

#include <gtest/gtest.h>

using namespace ccpp;

namespace ccpp {
void PrintTo(const PlannerInfo& p, std::ostream* os) { *os << p.name; }
}

namespace {

struct Case {
    std::string name;
    Grid grid;
};

const std::vector<Case>& cases() {
    static const std::vector<Case> all = [] {
        std::vector<Case> v = {
            {"single_cell", Grid(1, 1)},
            {"corridor_1x9", Grid(1, 9)},
            {"column_7x1", Grid(7, 1)},
            {"open_2x2", Grid(2, 2)},
            {"open_odd_7x9", Grid(7, 9)},
            {"one_wide_door", Grid::from_ascii({"....@....", "....@....", ".........", "....@...."})},
            {"pillar_ring", Grid::from_ascii({".....", ".@@@.", ".@@@.", "....."})},
        };
        for (const char* map : {"dev/empty-32-32", "dev/room-32-32-4", "dev/maze-32-32-2", "dev/maze-32-32-4",
                                "dev/random-32-32-20", "dev/den312d", "dev/warehouse-10-20-10-2-2",
                                "dev/Berlin_1_256", "floorplan_office_64"})
            v.push_back({map, Grid::load_movingai_map(std::string(CCPP_MAPS_DIR) + "/" + map + ".map")});
        return v;
    }();
    return all;
}

class Contract : public testing::TestWithParam<PlannerInfo> {
protected:
    void SetUp() override {
        if (GetParam().fn(Grid(2, 2), {0, 0}).note == kNotImplemented) GTEST_SKIP() << kNotImplemented;
    }
    // Plans and checks the path. Only an algorithm that is not complete may refuse a start.
    CoverageMetrics plan_and_check(const Grid& g, const Cell& start) {
        const CoverageResult result = GetParam().fn(g, start);
        const CoverageMetrics m = evaluate_coverage(g, start, result);
        if (!result.success) {
            EXPECT_FALSE(GetParam().complete) << "refused: " << result.note;
            EXPECT_TRUE(result.path.empty());
            EXPECT_FALSE(result.note.empty()) << "give the reason in note";
            return m;
        }
        EXPECT_FALSE(result.path.empty());
        if (!result.path.empty()) {
            EXPECT_TRUE(result.path.front() == start) << "path must begin at start";
        }
        EXPECT_EQ(m.invalid_moves, 0u) << "blocked cells or jumps";
        if (GetParam().complete) {
            EXPECT_EQ(m.covered_cells, m.reachable_free_cells) << "missed cells";
        }
        return m;
    }
};

} // namespace

TEST_P(Contract, ValidPathOnEveryMap) {
    for (const Case& c : cases()) {
        SCOPED_TRACE(c.name);
        plan_and_check(c.grid, find_largest_free_mega_start(c.grid));
    }
}

TEST_P(Contract, ValidPathFromEveryStart) {
    const Grid g = Grid::from_ascii({"...@....", "...@....", "........", "...@...."});
    for (int r = 0; r < g.rows(); ++r)
        for (int c = 0; c < g.cols(); ++c) {
            if (!g.is_free(r, c)) continue;
            SCOPED_TRACE("start (" + std::to_string(r) + "," + std::to_string(c) + ")");
            plan_and_check(g, {r, c});
        }
}

TEST_P(Contract, CoversAnOpenRoom) {
    EXPECT_EQ(plan_and_check(Grid(8, 8), {0, 0}).covered_cells, 64u);
}

TEST_P(Contract, SameInputSamePath) {
    for (const Case& c : cases()) {
        SCOPED_TRACE(c.name);
        const Cell start = find_largest_free_mega_start(c.grid);
        EXPECT_TRUE(GetParam().fn(c.grid, start).path == GetParam().fn(c.grid, start).path);
    }
}

INSTANTIATE_TEST_SUITE_P(All, Contract, testing::ValuesIn(all_planners()),
                         [](const testing::TestParamInfo<PlannerInfo>& info) { return info.param.name; });
