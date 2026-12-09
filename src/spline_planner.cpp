// SplinePlanner: grid_planner.py as a nav2_core::GlobalPlanner.
//
// grid_planner searched a 1 m lattice plus gap nodes against a KD-tree of Vicon points. Here the
// costmap gives an exact distance field (distance_field.cpp) and A* runs on the costmap cells
// themselves (8-connected), so no gap is missed and no gap nodes are needed. Then, as before:
// prune by line of sight, spline the corners with trajectory.cpp (= path_trajectory.plan), check
// the spline's clearance and add a midpoint where it cuts a corner. The output is the spline,
// densely sampled with its heading: what the TrajectoryController will re-time.
//
// Clearance: robot centres stay `clearance` from lethal cells (route_inflate 0.42 + TOL 0.025)
// and `wall` inside the costmap's edge. A start a little too close to something (>= escape_min)
// may leave: within escape_radius of it the clearance drops to what it has.
#include <algorithm>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <vector>

#include "nav2_core/exceptions.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "robochief_nav2_plugins/distance_field.hpp"
#include "robochief_nav2_plugins/trajectory.hpp"

namespace robochief_nav2_plugins
{
using P2 = std::array<double, 2>;

class SplinePlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer>, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    costmap_ros_ = costmap_ros;
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    auto d = [&](const std::string & p, double v) {
        nav2_util::declare_parameter_if_not_declared(node, name + "." + p, rclcpp::ParameterValue(v));
        return node->get_parameter(name + "." + p).as_double();
      };
    clearance_ = d("clearance", 0.445);
    wall_ = d("wall", 0.3);
    escape_min_ = d("escape_min", 0.30);
    escape_radius_ = d("escape_radius", 1.0);
    spline_slack_ = d("spline_slack", 0.03);   // the spline may come this much closer than the route
    sample_ = d("output_spacing", 0.05);
    // Limits only shape the corners here (the controller re-times): same as the controller's.
    lim_.v_max = d("max_linear_vel", 2.0);
    lim_.a_max = d("max_linear_acc", 3.0);
    lim_.w_max = d("max_angular_vel", 3.0);
    lim_.alpha_max = d("max_angular_acc", 6.0);
    lim_.wheel_max = d("max_wheel_vel", 150.0);
  }
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal) override
  {
    const auto t0 = clock_->now();
    auto * cm = costmap_ros_->getCostmap();
    {
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*cm->getMutex());
      df_.compute(cm->getCharMap(), cm->getSizeInCellsX(), cm->getSizeInCellsY(), cm->getResolution(),
        cm->getOriginX(), cm->getOriginY());
    }
    x0_ = df_.origin_x() + wall_;
    y0_ = df_.origin_y() + wall_;
    x1_ = df_.origin_x() + df_.size_x() * df_.resolution() - wall_;
    y1_ = df_.origin_y() + df_.size_y() * df_.resolution() - wall_;
    const P2 s{start.pose.position.x, start.pose.position.y}, g{goal.pose.position.x, goal.pose.position.y};
    esc_ = -1.0;
    const double ds0 = dist(s);
    if (ds0 >= escape_min_ && ds0 < clearance_) {esc_ = ds0 - 0.02; esc_at_ = s;}
    for (auto [what, p] : {std::pair<const char *, P2>{"start", s}, {"goal", g}}) {
      if (!free(p, clearance_)) {
        throw nav2_core::PlannerException(std::string("SplinePlanner: ") + what + " (" + std::to_string(p[0]) + ", " +
                std::to_string(p[1]) + ") is within " + std::to_string(clearance_) + " m of an obstacle (" +
                std::to_string(dist(p)) + ") or outside the arena");
      }
    }
    std::vector<P2> route = seg_free(s, g, clearance_) ? std::vector<P2>{s, g} : astar(s, g);

    // Spline through the route; refine where it cuts a corner.
    std::vector<Vec3> wps;
    for (size_t i = 0; i < route.size(); ++i) {wps.push_back({route[i][0], route[i][1], NAN});}
    wps.front()[2] = tf2::getYaw(start.pose.orientation);
    wps.back()[2] = tf2::getYaw(goal.pose.orientation);
    Trajectory tr;
    for (int it = 0;; ++it) {
      try {
        tr = plan(wps, lim_);
      } catch (const PlanError &) {   // already at the goal position: rotate in place / nothing
        return to_path({{s[0], s[1], wps.front()[2]}, {g[0], g[1], wps.back()[2]}}, start.header);
      }
      size_t bad = tr.P.size();
      for (size_t i = 0; i < tr.P.size(); i += 4) {
        if (!free({tr.P[i][0], tr.P[i][1]}, clearance_ - spline_slack_)) {bad = i; break;}
      }
      if (bad == tr.P.size()) {break;}
      const P2 q{tr.P[bad][0], tr.P[bad][1]};
      size_t k = 0;
      double best = 1e18;
      for (size_t i = 0; i + 1 < wps.size(); ++i) {
        const double dd = seg_dist(q, {wps[i][0], wps[i][1]}, {wps[i + 1][0], wps[i + 1][1]});
        if (dd < best) {best = dd; k = i;}
      }
      const double L = std::hypot(wps[k + 1][0] - wps[k][0], wps[k + 1][1] - wps[k][1]);
      if (it >= 30 || L < 2 * MIN_SPACING + 0.1) {
        throw nav2_core::PlannerException("SplinePlanner: the spline clips an obstacle near (" +
                std::to_string(q[0]) + ", " + std::to_string(q[1]) + ")");
      }
      wps.insert(wps.begin() + k + 1, Vec3{(wps[k][0] + wps[k + 1][0]) / 2, (wps[k][1] + wps[k + 1][1]) / 2, NAN});
    }
    // Dense output along the spline, every output_spacing m of travel.
    std::vector<Vec3> out{tr.P.front()};
    for (const auto & p : tr.P) {
      if (std::hypot(p[0] - out.back()[0], p[1] - out.back()[1]) >= sample_) {out.push_back(p);}
    }
    if (out.back() != tr.P.back()) {out.push_back(tr.P.back());}
    RCLCPP_INFO(logger_, "SplinePlanner: %zu route points, %zu waypoints, %zu poses, %.1f ms",
      route.size(), wps.size(), out.size(), (clock_->now() - t0).seconds() * 1e3);
    return to_path(out, start.header);
  }

private:
  double dist(const P2 & p) const {return df_.at(p[0], p[1], 0.0);}

  bool free(const P2 & p, double need) const
  {
    if (p[0] < x0_ || p[0] > x1_ || p[1] < y0_ || p[1] > y1_) {return false;}
    if (esc_ >= 0 && std::hypot(p[0] - esc_at_[0], p[1] - esc_at_[1]) < escape_radius_) {need = std::min(need, esc_);}
    return dist(p) >= need;
  }

  bool seg_free(const P2 & a, const P2 & b, double need) const
  {
    const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(b[0] - a[0], b[1] - a[1]) / 0.05)));
    for (int i = 0; i <= n; ++i) {
      if (!free({a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n}, need)) {return false;}
    }
    return true;
  }

  static double seg_dist(const P2 & p, const P2 & a, const P2 & b)
  {
    const double abx = b[0] - a[0], aby = b[1] - a[1];
    const double t = std::clamp(((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / std::max(abx * abx + aby * aby, 1e-12), 0.0, 1.0);
    return std::hypot(p[0] - a[0] - t * abx, p[1] - a[1] - t * aby);
  }

  // 8-connected A* over cell centres, then line-of-sight pruning. Start and goal are exact.
  std::vector<P2> astar(const P2 & s, const P2 & g)
  {
    const int nx = df_.size_x(), ny = df_.size_y();
    const double r = df_.resolution(), ox = df_.origin_x(), oy = df_.origin_y();
    auto cell = [&](const P2 & p) {
        return std::clamp(static_cast<int>((p[1] - oy) / r), 0, ny - 1) * nx +
               std::clamp(static_cast<int>((p[0] - ox) / r), 0, nx - 1);
      };
    auto centre = [&](int c) {return P2{ox + (c % nx + 0.5) * r, oy + (c / nx + 0.5) * r};};
    const int cs = cell(s), cg = cell(g);
    std::vector<float> best(nx * ny, 1e30f);
    std::vector<int> parent(nx * ny, -1);
    std::vector<uint8_t> ok(nx * ny, 2);   // 2 = not checked yet
    using QE = std::pair<float, int>;
    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;
    best[cs] = 0;
    open.push({0, cs});
    const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    while (!open.empty()) {
      auto [f, c] = open.top();
      open.pop();
      if (c == cg) {break;}
      const P2 pc = centre(c);
      const float h = static_cast<float>(std::hypot(g[0] - pc[0], g[1] - pc[1]));
      if (f > best[c] + h + 1e-4f) {continue;}
      for (int k = 0; k < 8; ++k) {
        const int x = c % nx + dx[k], y = c / nx + dy[k];
        if (x < 0 || y < 0 || x >= nx || y >= ny) {continue;}
        const int j = y * nx + x;
        if (ok[j] == 2) {ok[j] = j == cg || free(centre(j), clearance_);}
        if (!ok[j]) {continue;}
        const float nb = best[c] + static_cast<float>(k < 4 ? r : r * M_SQRT2);
        if (nb < best[j]) {
          best[j] = nb;
          parent[j] = c;
          const P2 pj = centre(j);
          open.push({nb + static_cast<float>(std::hypot(g[0] - pj[0], g[1] - pj[1])), j});
        }
      }
    }
    if (parent[cg] < 0 && cg != cs) {
      throw nav2_core::PlannerException("SplinePlanner: no route from (" + std::to_string(s[0]) + ", " +
              std::to_string(s[1]) + ") to (" + std::to_string(g[0]) + ", " + std::to_string(g[1]) + ")");
    }
    std::vector<P2> P{g};
    for (int c = parent[cg]; c >= 0 && c != cs; c = parent[c]) {P.push_back(centre(c));}
    P.push_back(s);
    std::reverse(P.begin(), P.end());
    std::vector<P2> out{P.front()};
    for (size_t i = 0; i + 1 < P.size();) {   // farthest point in line of sight
      size_t j = P.size() - 1;
      while (j > i + 1 && !seg_free(P[i], P[j], clearance_)) {--j;}
      out.push_back(P[j]);
      i = j;
    }
    return out;
  }

  nav_msgs::msg::Path to_path(const std::vector<Vec3> & pts, const std_msgs::msg::Header & h) const
  {
    nav_msgs::msg::Path path;
    path.header = h;
    path.header.stamp = clock_->now();
    for (const auto & p : pts) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = p[0];
      ps.pose.position.y = p[1];
      tf2::Quaternion q;
      q.setRPY(0, 0, p[2]);
      ps.pose.orientation = tf2::toMsg(q);
      path.poses.push_back(ps);
    }
    return path;
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("SplinePlanner")};
  rclcpp::Clock::SharedPtr clock_;
  Limits lim_;
  DistanceField df_;
  double clearance_, wall_, escape_min_, escape_radius_, spline_slack_, sample_;
  double x0_ = 0, y0_ = 0, x1_ = 0, y1_ = 0, esc_ = -1.0;
  P2 esc_at_{0, 0};
};

}  // namespace robochief_nav2_plugins

PLUGINLIB_EXPORT_CLASS(robochief_nav2_plugins::SplinePlanner, nav2_core::GlobalPlanner)
