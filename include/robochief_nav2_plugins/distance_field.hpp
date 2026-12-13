// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Exact Euclidean distance (m) from every costmap cell to the nearest lethal cell
// (Felzenszwalb & Huttenlocher, two 1-D passes, O(cells)). Shared by the SplinePlanner
// (route clearance) and the TrajectoryController
// (avoidance), so both use the robot's real clearance rather than inflation-cost tuning.
#pragma once

#include <cstdint>
#include <vector>

namespace robochief_nav2_plugins
{

class DistanceField
{
public:
  // grid: row-major size_x * size_y costs; a cell is an obstacle when cost >= obstacle_cost
  // (254 = nav2 LETHAL_OBSTACLE; 255 = NO_INFORMATION counts as free).
  void compute(const unsigned char * grid, unsigned size_x, unsigned size_y, double resolution,
    double origin_x, double origin_y, unsigned char obstacle_cost = 254);
  // Distance (m) at a world point; `outside` beyond the grid. No obstacles at all -> large.
  double at(double wx, double wy, double outside = 0.0) const;
  bool empty() const {return d_.empty();}
  bool any_obstacle() const {return any_;}
  unsigned size_x() const {return nx_;}
  unsigned size_y() const {return ny_;}
  double resolution() const {return res_;}
  double origin_x() const {return ox_;}
  double origin_y() const {return oy_;}

private:
  std::vector<float> d_;
  unsigned nx_ = 0, ny_ = 0;
  double res_ = 0.05, ox_ = 0, oy_ = 0;
  bool any_ = false;
};

}  // namespace robochief_nav2_plugins
