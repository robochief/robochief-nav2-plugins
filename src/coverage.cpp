// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_nav2_plugins/coverage.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robochief_nav2_plugins
{

bool inside(const std::vector<Pt> & poly, const Pt & p)
{
  bool in = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Pt & a = poly[i], & b = poly[j];
    if ((a[1] > p[1]) != (b[1] > p[1]) &&
      p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]) {in = !in;}
  }
  return in;
}

double edge_distance(const std::vector<Pt> & poly, const Pt & p)
{
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const double dx = poly[i][0] - poly[j][0], dy = poly[i][1] - poly[j][1], l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((p[0] - poly[j][0]) * dx + (p[1] - poly[j][1]) * dy) / l2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    best = std::min(best, std::hypot(p[0] - poly[j][0] - t * dx, p[1] - poly[j][1] - t * dy));
  }
  return best;
}

std::vector<std::vector<Pt>> coverage_runs(const std::vector<Pt> & poly, const Pt & start, double yaw,
  double spacing, double margin, double step, const std::function<bool(const Pt &)> & is_free)
{
  if (poly.size() < 3 || spacing <= 0 || step <= 0) {return {};}
  // (a, c) = along / across the start heading, relative to the start
  const double ux = std::cos(yaw), uy = std::sin(yaw);
  auto world = [&](double a, double c) {return Pt{start[0] + a * ux - c * uy, start[1] + a * uy + c * ux};};
  double amin = 1e18, amax = -1e18, cmin = 1e18, cmax = -1e18;
  for (const Pt & p : poly) {
    const double dx = p[0] - start[0], dy = p[1] - start[1], a = dx * ux + dy * uy, c = -dx * uy + dy * ux;
    amin = std::min(amin, a); amax = std::max(amax, a); cmin = std::min(cmin, c); cmax = std::max(cmax, c);
  }
  const double c0 = cmin + margin, c1 = cmax - margin;
  if (c1 < c0) {return {};}
  const int n = static_cast<int>(std::ceil((c1 - c0) / spacing - 1e-9)) + 1;
  const double dc = n > 1 ? (c1 - c0) / (n - 1) : 0.0;
  auto ok = [&](const Pt & p) {return inside(poly, p) && edge_distance(poly, p) >= margin - 1e-3 && is_free(p);};

  // Free intervals [a_lo, a_hi] of every lane, lanes in sweep order
  struct Lane {double c; std::vector<std::array<double, 2>> iv;};
  std::vector<Lane> lanes;
  for (int k = 0; k < n; ++k) {
    Lane l{n > 1 ? c0 + k * dc : 0.5 * (c0 + c1), {}};
    bool open = false;
    for (double a = amin; a <= amax + 1e-9; a += step) {
      if (ok(world(a, l.c))) {
        if (!open) {l.iv.push_back({a, a});}
        l.iv.back()[1] = a;
        open = true;
      } else {
        open = false;
      }
    }
    l.iv.erase(std::remove_if(l.iv.begin(), l.iv.end(), [&](auto & v) {return v[1] - v[0] < step / 2;}),
      l.iv.end());
    if (!l.iv.empty()) {lanes.push_back(l);}
  }
  if (lanes.empty()) {return {};}
  if (std::abs(lanes.back().c) < std::abs(lanes.front().c)) {std::reverse(lanes.begin(), lanes.end());}

  auto segment_free = [&](const Pt & p, const Pt & q, bool in_polygon) {
      const double len = std::hypot(q[0] - p[0], q[1] - p[1]);
      const int m = std::max(1, static_cast<int>(std::ceil(len / step)));
      for (int i = 0; i <= m; ++i) {
        const Pt s{p[0] + (q[0] - p[0]) * i / m, p[1] + (q[1] - p[1]) * i / m};
        if (!is_free(s) || (in_polygon && !inside(poly, s))) {return false;}
      }
      return true;
    };

  // First lane is entered at its end nearest the start; then alternate.
  bool fwd = std::abs(lanes[0].iv.front()[0]) <= std::abs(lanes[0].iv.back()[1]);
  std::vector<std::vector<Pt>> runs;
  Pt last{};
  // Lanes in strict order, so an obstacle splits every lane it crosses into a jump around
  // it; a cell decomposition (sweep each side separately) avoids that if those jumps cost too much.
  for (Lane & l : lanes) {
    if (!fwd) {std::reverse(l.iv.begin(), l.iv.end());}
    for (const auto & v : l.iv) {
      const Pt entry = world(fwd ? v[0] : v[1], l.c), exit = world(fwd ? v[1] : v[0], l.c);
      if (runs.empty()) {
        runs.emplace_back();
        if (segment_free(start, entry, false)) {runs.back().push_back(start);}
      } else if (!segment_free(last, entry, true)) {
        runs.emplace_back();
      }
      runs.back().push_back(entry);
      runs.back().push_back(exit);
      last = exit;
    }
    fwd = !fwd;
  }
  return runs;
}

std::vector<Pt> round_corners(const std::vector<Pt> & run, double turn, double step)
{
  std::vector<Pt> out;
  if (run.empty()) {return out;}
  auto line = [&](const Pt & a, const Pt & b) {  // a included, b not
      const int m = std::max(1, static_cast<int>(std::ceil(std::hypot(b[0] - a[0], b[1] - a[1]) / step)));
      for (int k = 0; k < m; ++k) {out.push_back({a[0] + (b[0] - a[0]) * k / m, a[1] + (b[1] - a[1]) * k / m});}
    };
  Pt cur = run[0];
  for (size_t i = 1; i + 1 < run.size(); ++i) {
    const Pt & a = run[i - 1], & b = run[i], & c = run[i + 1];
    const double l1 = std::hypot(b[0] - a[0], b[1] - a[1]), l2 = std::hypot(c[0] - b[0], c[1] - b[1]);
    if (l1 < 1e-9 || l2 < 1e-9) {continue;}
    const double t = std::min({turn, 0.5 * l1, 0.5 * l2});
    const Pt p1{b[0] - (b[0] - a[0]) / l1 * t, b[1] - (b[1] - a[1]) / l1 * t};
    const Pt p2{b[0] + (c[0] - b[0]) / l2 * t, b[1] + (c[1] - b[1]) / l2 * t};
    line(cur, p1);
    const int m = std::max(2, static_cast<int>(std::ceil(2 * t / step)));
    for (int k = 0; k < m; ++k) {
      const double s = static_cast<double>(k) / m, u = 1 - s;
      out.push_back({u * u * p1[0] + 2 * s * u * b[0] + s * s * p2[0], u * u * p1[1] + 2 * s * u * b[1] + s * s * p2[1]});
    }
    cur = p2;
  }
  line(cur, run.back());
  out.push_back(run.back());
  return out;
}

}  // namespace robochief_nav2_plugins
