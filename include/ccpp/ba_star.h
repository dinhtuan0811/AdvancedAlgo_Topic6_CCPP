// BA* (Viet et al. 2013): boustrophedon motions + A* to the nearest backtracking point.
// Rules for the returned path: see planners.h.
#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

namespace ccpp {

CoverageResult plan_ba_star(const Grid& grid, const Cell& start);

} // namespace ccpp
