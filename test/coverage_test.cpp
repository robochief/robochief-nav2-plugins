// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Self-check for coverage_runs: a 6 x 4 m room with a round obstacle, start at a corner.
#undef NDEBUG  // the checks must run in Release builds too
#include <cassert>
#include <cmath>
#include <cstdio>

#include "robochief_nav2_plugins/coverage.hpp"

using robochief_nav2_plugins::Pt;

static double seg_dist(const Pt & p, const Pt & a, const Pt & b)
{
  const double dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy;
  double t = l2 > 0 ? ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2 : 0;
  t = t < 0 ? 0 : t > 1 ? 1 : t;
  return std::hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
}

int main()
{
  const std::vector<Pt> room{{0, 0}, {6, 0}, {6, 4}, {0, 4}};
  const double spacing = 0.5, margin = 0.3, clear = 0.5;
  auto is_free = [&](const Pt & p) {return std::hypot(p[0] - 3, p[1] - 2) - 0.4 >= clear;};
  const Pt start{0.5, 0.5};
  const auto runs = robochief_nav2_plugins::coverage_runs(room, start, 0.0, spacing, margin, 0.05, is_free);

  assert(!runs.empty() && runs[0][0] == start);       // begins at the start pose
  assert(runs.size() > 1);                            // the obstacle forces navigated jumps
  std::vector<std::array<Pt, 2>> lanes;
  for (const auto & r : runs) {
    for (size_t i = 0; i + 1 < r.size(); ++i) {lanes.push_back({r[i], r[i + 1]});}
    for (const Pt & p : r) {assert(is_free(p) && robochief_nav2_plugins::inside(room, p));}
  }
  // Rounded corners: dense, starts and ends on the run, and still free and inside the room.
  for (const auto & r : runs) {
    const auto d = robochief_nav2_plugins::round_corners(r, 0.3, 0.05);
    assert(d.front() == r.front() && d.back() == r.back());
    for (size_t i = 0; i < d.size(); ++i) {
      assert(is_free(d[i]) && robochief_nav2_plugins::inside(room, d[i]));
      if (i) {assert(std::hypot(d[i][0] - d[i - 1][0], d[i][1] - d[i - 1][1]) <= 0.051);}
    }
  }
  // Every free point at least `margin` inside the room is within spacing / 2 of the driven lines,
  // except a band up to one spacing wide around obstacles (lanes are cut there; no contour pass).
  int checked = 0;
  for (double x = margin; x <= 6 - margin; x += 0.1) {
    for (double y = margin; y <= 4 - margin; y += 0.1) {
      if (std::hypot(x - 3, y - 2) - 0.4 < clear + spacing) {continue;}
      double d = 1e9;
      for (const auto & s : lanes) {d = std::min(d, seg_dist({x, y}, s[0], s[1]));}
      if (d > spacing / 2 + 0.06) {std::printf("uncovered %.2f %.2f (%.2f m)\n", x, y, d); return 1;}
      ++checked;
    }
  }
  // Heading 90 deg sweeps the other way: first lane runs along +y.
  const auto vr = robochief_nav2_plugins::coverage_runs(room, start, M_PI / 2, spacing, margin, 0.05, is_free);
  assert(std::abs(vr[0][1][0] - vr[0][2][0]) < 1e-6 && vr[0][2][1] > vr[0][1][1]);
  // A heading a hair off the axes (as clicked in RViz) keeps the outer lanes on the margin.
  const auto hr = robochief_nav2_plugins::coverage_runs(room, start, 1e-5, spacing, margin, 0.05, is_free);
  assert(std::abs(hr[0][1][1] - margin) < 0.01);
  std::printf("coverage ok: %zu runs, %d points covered\n", runs.size(), checked);
  return 0;
}
