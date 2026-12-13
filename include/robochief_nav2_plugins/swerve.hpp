// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Map-aware, speed-controlled swerve for the TrajectoryController (no ROS).
//
// The planned path stays; the reference is shifted sideways by a smooth bump d(s) (Frenet offset
// along the path's left normal), so a holonomic robot strafes past an obstacle at its heading.
// - Trigger: the path ahead (at the current offset) comes within stop_clear of an obstacle, or
//   the current bump no longer keeps its clearance.
// - Candidates: offsets D in [-max_offset, max_offset]; one fits if the swerved part keeps at
//   least clear_min from every obstacle in the distance field (walls, Vicon objects, robots).
// - Speed: on the swerved part the clearance must be clear_min + clear_gain * v (at most
//   clear_max), and the lateral acceleration v^2 |d''| at most lateral_acc; the reference may
//   only be as fast as it can still brake to every such limit ahead (brake_acc).
// - Choice: the smallest |D| whose pass needs no slowing down, else the fastest pass. A bump is kept while
//   it still fits (no side flapping). Nothing fits: hold the offset and brake before the
//   obstacle (blocked), as the plain hold-back did.
#pragma once

#include <functional>
#include <limits>
#include <vector>

namespace robochief_nav2_plugins
{

struct SwerveParams
{
  double max_offset = 1.0, offset_step = 0.1;
  double clear_min = 0.5, clear_max = 1.0, clear_gain = 0.1;   // m, m, s
  double lateral_acc = 2.5, brake_acc = 2.4;                   // m/s^2
  double stop_clear = 0.37, brake_buffer = 0.15;               // m
};

// d(s): d0 at s0, cosine to D by s1, hold to s2, cosine back to 0 by s3. Default = no offset.
struct Bump
{
  double s0 = 0, d0 = 0, s1 = 0, D = 0, s2 = 0, s3 = 0;
  double d(double s) const;
  double d1(double s) const;   // d/ds
  double d2(double s) const;   // d2/ds2
  bool zero() const {return D == 0.0 && d0 == 0.0;}
};

// Path ahead of the reference, about every 5 cm: arc length, point, left normal, planned speed.
struct PathSample {double s, x, y, nx, ny, v;};

class Swerve
{
public:
  SwerveParams p;
  Bump bump;
  bool blocked = false;
  // ahead[0] = the reference now. clear(x, y) = distance (m) to the nearest obstacle.
  // Returns the speed cap (m/s along the path) for the reference now.
  double update(const std::vector<PathSample> & ahead, const std::function<double(double, double)> & clear);
  void reset() {bump = Bump(); blocked = false;}

private:
  // Speed cap now of a bump over `ahead` (braking to every limit ahead); v_pass = the slowest limit
  // on its swerved part. fits = no point too close (else that point is a stop) and v_pass >= 0.2.
  double cap(const Bump & b, const std::vector<PathSample> & ahead,
    const std::function<double(double, double)> & clear, bool & fits, double & v_pass) const;
};

}  // namespace robochief_nav2_plugins
