// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Boustrophedon coverage of a polygon from a start pose (no ROS): lanes parallel to the start
// heading, `spacing` apart (or less, evenly spread), `margin` inside the polygon's edges, cut where
// `is_free` fails (obstacles). Lanes are swept from the side nearest the start, alternating
// direction. Consecutive lane pieces joined by a free straight line inside the polygon form one
// run; a blocked connection starts a new run (the caller navigates between runs).
#pragma once

#include <array>
#include <functional>
#include <vector>

namespace robochief_nav2_plugins
{

using Pt = std::array<double, 2>;

bool inside(const std::vector<Pt> & poly, const Pt & p);
double edge_distance(const std::vector<Pt> & poly, const Pt & p);

// Runs of lane end points. The first run begins at `start` when it can reach the first lane in a
// straight free line. `step` = sampling along lanes and connections (m).
std::vector<std::vector<Pt>> coverage_runs(const std::vector<Pt> & poly, const Pt & start, double yaw,
  double spacing, double margin, double step, const std::function<bool(const Pt &)> & is_free);

// Dense points (every `step` m) along a run with each corner rounded by a quadratic Bezier that
// starts `turn` m before it (at most half of either leg). The curve stays inside the corner's
// triangle, so it only crosses ground the straight run already crossed or encloses, and the lanes
// stay straight up to the turn (the TrajectoryController's spline would otherwise swing wide).
std::vector<Pt> round_corners(const std::vector<Pt> & run, double turn, double step);

}  // namespace robochief_nav2_plugins
