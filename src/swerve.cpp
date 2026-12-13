// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_nav2_plugins/swerve.hpp"

#include <algorithm>
#include <cmath>

namespace robochief_nav2_plugins
{
namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kSwerved = 0.02;   // m of offset from which a point counts as swerved
constexpr double kCrawl = 0.2;      // m/s: a pass slower than this does not count as fitting
}

double Bump::d(double s) const
{
  if (s < s2) {
    const double r = std::clamp((s - s0) / std::max(s1 - s0, 1e-6), 0.0, 1.0);
    return d0 + (D - d0) * (1 - std::cos(M_PI * r)) / 2;
  }
  const double r = std::clamp((s - s2) / std::max(s3 - s2, 1e-6), 0.0, 1.0);
  return D * (1 + std::cos(M_PI * r)) / 2;
}

double Bump::d1(double s) const
{
  if (s < s2) {
    const double L = s1 - s0;
    return (s > s0 && s < s1 && L > 1e-6) ? (D - d0) * M_PI * std::sin(M_PI * (s - s0) / L) / (2 * L) : 0.0;
  }
  const double L = s3 - s2;
  return (s < s3 && L > 1e-6) ? -D * M_PI * std::sin(M_PI * (s - s2) / L) / (2 * L) : 0.0;
}

double Bump::d2(double s) const
{
  if (s < s2) {
    const double L = s1 - s0;
    return (s > s0 && s < s1 && L > 1e-6) ? (D - d0) * M_PI * M_PI * std::cos(M_PI * (s - s0) / L) / (2 * L * L) : 0.0;
  }
  const double L = s3 - s2;
  return (s < s3 && L > 1e-6) ? -D * M_PI * M_PI * std::cos(M_PI * (s - s2) / L) / (2 * L * L) : 0.0;
}

double Swerve::cap(const Bump & b, const std::vector<PathSample> & ahead,
  const std::function<double(double, double)> & clear, bool & fits, double & v_pass) const
{
  fits = true;
  v_pass = kInf;
  const PathSample & a0 = ahead.front();
  const double d_here = b.d(a0.s);
  // Already inside a margin (e.g. starting next to something): only getting closer counts.
  const double here = clear(a0.x + d_here * a0.nx, a0.y + d_here * a0.ny);
  double v_cap = kInf;
  for (const PathSample & q : ahead) {
    const double d = b.d(q.s), c = clear(q.x + d * q.nx, q.y + d * q.ny);
    const bool swerved = std::abs(d) >= kSwerved;
    double v = kInf;
    if (c < (swerved ? p.clear_min : p.stop_clear) && c < here - 0.01) {
      fits = false;
      v = 0.0;
    } else if (swerved) {
      if (c < p.clear_max) {v = std::max(0.0, (c - p.clear_min) / p.clear_gain);}
      const double k = std::abs(b.d2(q.s));
      if (k > 1e-9) {v = std::min(v, std::sqrt(p.lateral_acc / k));}
      v_pass = std::min(v_pass, v);
    }
    if (v < kInf) {
      const double ds = std::max(0.0, q.s - a0.s - (v == 0.0 ? p.brake_buffer : 0.0));
      v_cap = std::min(v_cap, std::sqrt(v * v + 2 * p.brake_acc * ds));
    }
  }
  if (v_pass < kCrawl) {fits = false;}
  return v_cap;
}

double Swerve::update(const std::vector<PathSample> & ahead, const std::function<double(double, double)> & clear)
{
  if (ahead.empty()) {return kInf;}
  bool fits = false;
  double v_pass = 0;
  const double keep = cap(bump, ahead, clear, fits, v_pass);
  if (fits) {
    blocked = false;
    return keep;
  }
  // Where does the path ahead (no offset) come too close, and for how long?
  const PathSample & a0 = ahead.front();
  const double here = clear(a0.x, a0.y);
  double s_a = -1, s_b = -1;
  for (const PathSample & q : ahead) {
    const double c = clear(q.x, q.y);
    if (c < p.stop_clear && c < here - 0.01) {
      if (s_a < 0) {s_a = q.s;}
      s_b = q.s;
    } else if (s_a >= 0) {
      break;
    }
  }
  const double d0 = bump.d(a0.s), v_now = a0.v;
  if (s_a < 0) {s_a = s_b = a0.s + 0.5;}   // only the current bump is too close: move off it
  // Candidates: -max..max (and 0 = back onto the path); key = (slower than now while passing,
  // |D| or -passing speed): the smallest offset that keeps the speed, else the fastest pass.
  const int n = std::max(1, static_cast<int>(std::round(p.max_offset / std::max(p.offset_step, 1e-3))));
  bool found = false;
  Bump best;
  double best_cap = 0;
  std::pair<int, double> best_key{2, 0};
  for (int k = -n; k <= n && p.max_offset > 0; ++k) {
    const double D = p.max_offset * k / n;
    if (k == 0 && std::abs(d0) < kSwerved) {continue;}
    Bump b;
    b.s0 = a0.s; b.d0 = d0; b.D = D;
    b.s1 = std::max(a0.s + 0.3, s_a - 0.4);
    b.s2 = std::max(b.s1, s_b + 0.4);
    b.s3 = b.s2 + std::max(1.0, M_PI * v_now * std::sqrt(std::abs(D) / (2 * p.lateral_acc)));
    bool ok = false;
    double vp = 0;
    const double c = cap(b, ahead, clear, ok, vp);
    if (!ok) {continue;}
    const std::pair<int, double> key = vp >= v_now - 1e-3 ? std::make_pair(0, std::abs(D)) : std::make_pair(1, -vp);
    if (!found || key < best_key) {found = true; best = b; best_cap = c; best_key = key;}
  }
  if (found) {
    bump = best;
    blocked = false;
    return best_cap;
  }
  // Nothing fits: hold the current offset and brake before the obstacle.
  bump = Bump{a0.s, d0, a0.s, d0, s_b + 1.0, s_b + 2.0};
  blocked = true;
  bool unused;
  double unused_v;
  return cap(bump, ahead, clear, unused, unused_v);
}

}  // namespace robochief_nav2_plugins
