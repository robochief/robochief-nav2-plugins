// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// plan() re-planned at speed (v0) at every distance before a corner and before a stop: never a
// runaway (a 100 s plan = a dead stop on the straight), never braking harder than 1.5 a_max.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "robochief_nav2_plugins/trajectory.hpp"
using namespace robochief_nav2_plugins;

int main()
{
  Limits l;
  l.v_max = 5; l.a_max = 3; l.a_dec = 0; l.w_max = 3; l.alpha_max = 6; l.wheel_max = 150; l.smooth = 0.15;
  int bad = 0;
  for (bool corner : {true, false}) {
    for (double v0 : {2.0, 3.5, 5.0}) {
      const double stop = v0 * v0 / (2 * l.a_max);
      for (double L = stop + 0.15 * v0 / 2; L < 12; L += 0.05) {   // from just enough room on
        std::vector<Vec3> w{{-L, 0, 0}, {0, 0, 0}};
        if (corner) {     // as a fleet manager sends it: a curve from 0.5 m before the corner
          for (int i = 1; i <= 10; ++i) {const double u = i / 10.0; w.push_back({0.5 - 0.5 * (1 - u) * (1 - u), 0.5 * u * u, 0});}
          w.push_back({0.5, 5, 0});
        }
        const auto tr = plan(w, l, v0);
        const double T = tr.duration(), a = tr.peaks().a, len = L + (corner ? 5.3 : 0);
        if (T > len / 0.5 + 3 || a > 1.5 * l.a_max * 1.1) {
          if (++bad < 12) {std::printf("%s v0 %.1f L %.2f: T %.1f s, peak a %.1f\n", corner ? "corner" : "stop", v0, L, T, a);}
        }
      }
    }
  }
  // Out and back on one line (waypoints 3 m ahead, then 2 m back): the turning point stays.
  if (simplify({{0, 0}, {1.5, 0}, {3, 0}, {2, 0}, {1, 0}}, 0.02).size() != 3) {++bad; std::printf("simplify lost a turning point\n");}
  std::printf(bad ? "FAILED: %d plans\n" : "ok\n", bad);
  return bad > 0;
}
