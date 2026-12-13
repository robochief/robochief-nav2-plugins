// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Self-check for Swerve on a straight path along +x at 2 m/s, with box obstacles.
#undef NDEBUG  // the checks must run in Release builds too
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "robochief_nav2_plugins/swerve.hpp"

using robochief_nav2_plugins::PathSample;
using robochief_nav2_plugins::Swerve;

struct Box {double cx, cy, w, h;};

static double clear(const std::vector<Box> & boxes, double x, double y)
{
  double best = 1e9;
  for (const Box & b : boxes) {
    const double qx = std::abs(x - b.cx) - b.w / 2, qy = std::abs(y - b.cy) - b.h / 2;
    best = std::min(best, std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0));
  }
  return best;
}

static std::vector<PathSample> ahead(double s0, double v = 2.0, double len = 8.0)
{
  std::vector<PathSample> a;
  for (double s = s0; s <= s0 + len; s += 0.05) {a.push_back({s, s, 0.0, 0.0, 1.0, v});}
  return a;
}

// Smallest clearance along the swerved part of the bump over the window.
static double swerved_clearance(const Swerve & sw, const std::vector<Box> & boxes, double s0)
{
  double m = 1e9;
  for (const auto & q : ahead(s0)) {
    const double d = sw.bump.d(q.s);
    if (std::abs(d) >= 0.02) {m = std::min(m, clear(boxes, q.x, d));}
  }
  return m;
}

int main()
{
  // 1. Open floor, 1 m box slightly left of the path: swerve right (D < 0), within 1 m, keeping
  //    0.5 m; and no slowing needed with that much room.
  {
    const std::vector<Box> boxes{{8, 0.15, 1, 1}};
    auto f = [&](double x, double y) {return clear(boxes, x, y);};
    Swerve sw;
    const double cap = sw.update(ahead(4), f);
    assert(!sw.blocked && sw.bump.D < 0 && sw.bump.D >= -1.0);
    assert(swerved_clearance(sw, boxes, 4) >= 0.5 - 1e-9);
    assert(cap >= 2.0);
    const double D = sw.bump.D;
    sw.update(ahead(4.5), f);   // still fits: kept, not re-planned
    assert(sw.bump.D == D);
    std::printf("open floor: D %.2f m, clearance %.2f m, cap %.1f m/s\n", D, swerved_clearance(sw, boxes, 4), cap);
  }
  // 2. Same box, fleet limit 0.25 m (stay in the grid cell): nothing fits -> blocked, and the cap
  //    is the braking speed to stop short of it.
  {
    const std::vector<Box> boxes{{8, 0.15, 1, 1}};
    Swerve sw;
    sw.p.max_offset = 0.25;
    const double cap = sw.update(ahead(4), [&](double x, double y) {return clear(boxes, x, y);});
    assert(sw.blocked && cap < 2.0 * std::sqrt(2 * 2.4 * 3.4) / 2.0 + 0.5);
    std::printf("max offset 0.25: blocked, brake cap %.1f m/s\n", cap);
  }
  // 3. 2.2 m corridor (walls 1.1 m off the path), box by the lower wall: only the upper side fits
  //    (0.3-0.6 m up), and passing at most 0.65 m clear caps the speed at 1.5 m/s (0.5 + 0.1 v).
  {
    const std::vector<Box> boxes{{8, 1.6, 30, 1}, {8, -1.6, 30, 1}, {8, -0.5, 0.6, 0.6}};
    auto f = [&](double x, double y) {return clear(boxes, x, y);};
    Swerve sw;
    const double far = sw.update(ahead(4), f);       // 3.4 m out: still room to brake
    assert(!sw.blocked && sw.bump.D > 0 && sw.bump.D <= 1.0 && far >= 2.0);
    const double c = swerved_clearance(sw, boxes, 4);
    const double cap = sw.update(ahead(8), f);        // beside the box: the same bump, slow
    assert(c >= 0.5 - 1e-9 && cap < 2.0 && cap > 0.5);
    std::printf("corridor: D %.2f m, clearance %.2f m, cap %.2f m/s\n", sw.bump.D, c, cap);
  }
  // 4. Corridor with the box in the middle and no room on either side: blocked.
  {
    const std::vector<Box> boxes{{8, 1.7, 30, 1}, {8, -1.7, 30, 1}, {8, 0.0, 0.8, 0.8}};
    Swerve sw;
    sw.update(ahead(4), [&](double x, double y) {return clear(boxes, x, y);});
    assert(sw.blocked);
  }
  // 5. Nothing near the path: no bump, no cap.
  {
    Swerve sw;
    const double cap = sw.update(ahead(0), [](double, double) {return 1e9;});
    assert(sw.bump.zero() && !sw.blocked && std::isinf(cap));
  }
  std::printf("swerve ok\n");
  return 0;
}
