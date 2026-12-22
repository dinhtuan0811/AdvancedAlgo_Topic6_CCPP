// Wavefront coverage (Zelinsky et al. 1993): distance transform, visit far cells first.
// Rules for the returned path: see planners.h.
#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

namespace ccpp {

CoverageResult plan_wavefront(const Grid& grid, const Cell& start);

} // namespace ccpp
