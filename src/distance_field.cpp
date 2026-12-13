// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_nav2_plugins/distance_field.hpp"

#include <cmath>
#include <limits>

namespace robochief_nav2_plugins
{
namespace
{
constexpr float INF = 1e12f;

// 1-D squared distance transform of f (Felzenszwalb).
void dt1d(const float * f, float * d, int n, std::vector<int> & v, std::vector<float> & z)
{
  int k = 0;
  v[0] = 0;
  z[0] = -INF;
  z[1] = INF;
  for (int q = 1; q < n; ++q) {
    float s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0f * q - 2.0f * v[k]);
    while (s <= z[k]) {
      --k;
      s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0f * q - 2.0f * v[k]);
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = INF;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {++k;}
    d[q] = (q - v[k]) * (q - v[k]) + f[v[k]];
  }
}
}  // namespace

void DistanceField::compute(const unsigned char * grid, unsigned size_x, unsigned size_y, double resolution,
  double origin_x, double origin_y, unsigned char obstacle_cost)
{
  nx_ = size_x; ny_ = size_y; res_ = resolution; ox_ = origin_x; oy_ = origin_y;
  const size_t n = static_cast<size_t>(nx_) * ny_;
  d_.assign(n, 0.0f);
  any_ = false;
  for (size_t i = 0; i < n; ++i) {
    const bool occ = grid[i] >= obstacle_cost && grid[i] != 255;
    any_ = any_ || occ;
    d_[i] = occ ? 0.0f : INF;
  }
  if (!any_) {return;}
  const unsigned m = std::max(nx_, ny_);
  std::vector<float> f(m), out(m), z(m + 1);
  std::vector<int> v(m);
  for (unsigned x = 0; x < nx_; ++x) {          // columns
    for (unsigned y = 0; y < ny_; ++y) {f[y] = d_[y * nx_ + x];}
    dt1d(f.data(), out.data(), ny_, v, z);
    for (unsigned y = 0; y < ny_; ++y) {d_[y * nx_ + x] = out[y];}
  }
  for (unsigned y = 0; y < ny_; ++y) {          // rows
    dt1d(&d_[y * nx_], out.data(), nx_, v, z);
    for (unsigned x = 0; x < nx_; ++x) {d_[y * nx_ + x] = std::sqrt(out[x]) * res_;}
  }
}

double DistanceField::at(double wx, double wy, double outside) const
{
  if (d_.empty()) {return outside;}
  if (!any_) {return 1e6;}
  const double fx = (wx - ox_) / res_, fy = (wy - oy_) / res_;
  if (fx < 0 || fy < 0 || fx >= nx_ || fy >= ny_) {return outside;}
  return d_[static_cast<unsigned>(fy) * nx_ + static_cast<unsigned>(fx)];
}

}  // namespace robochief_nav2_plugins
