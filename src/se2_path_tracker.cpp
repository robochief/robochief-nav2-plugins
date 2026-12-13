// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// SE(2) path tracker: a Nav2 controller for holonomic bodies whose heading
// matters as much as their position -- a robochief formation carrying a
// payload along a Smac lattice path (the piano movers problem).
//
// Why not MPPI / RPP / DWB: those treat the path's orientation as a soft hint
// (or ignore it). A lattice path through a narrow gap is only collision-free
// at the headings it was planned with; MPPI sampled its way to the gap at the
// wrong heading and then could not find a collision-free rollout through it.
// This controller tracks x, y and yaw together:
//
//   * Progress is the robot projected onto the path segments (not the
//     nearest path pose -- see computeVelocityCommands), measured in an SE(2)
//     metric, d = |dxy| + R * |dyaw|, with R the footprint's circumscribed
//     radius: how far the farthest point of the body moves. An in-place rotation therefore has a real length, so the
//     lookahead walks through rotation segments instead of skipping them.
//   * The target is the path pose interpolated a short SE(2) distance ahead
//     (continuous, so in-place rotation steps -- ~10 deg, i.e. ~0.2 m of
//     end travel for a 2 m payload -- do not make it jump). The lookahead is
//     kept short because steering straight at it blends rotation into
//     translation: at a gap, a long lookahead starts turning the payload
//     before it is through.
//   * The command steers straight at that pose and is scaled UNIFORMLY to
//     the speed limit -- never clipped per axis, which would bend the motion
//     off the planned SE(2) direction (same argument as the formation
//     allocator's global wheel scaling).
//   * Speed drops to near_obstacle_speed while the footprint outline is in
//     the costmap's high-cost band of an obstacle (cost >= near_obstacle_cost,
//     ~0.18 m beyond the inscribed radius by default): lattice paths may pass within
//     centimetres, and at full speed a few cm of tracking error in Gazebo
//     put a payload end into a rack.
//   * The commanded motion itself (current pose -> target pose) is checked
//     with the full footprint. Not a constant-twist extrapolation: the path
//     curves, and a straight-line prediction flags collisions in tight spots
//     that the path does not have. A real one fails the controller so the
//     BT replans.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/utils.h"

namespace robochief_nav2_plugins
{

namespace
{
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

struct Pose2 {double x, y, yaw;};
}  // namespace

class SE2PathTracker : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    name_ = name;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    logger_ = node->get_logger();
    clock_ = node->get_clock();

    auto declare = [&](const std::string & p, double v) {
        nav2_util::declare_parameter_if_not_declared(node, name + "." + p, rclcpp::ParameterValue(v));
        return node->get_parameter(name + "." + p).as_double();
      };
    lookahead_ = declare("lookahead_dist", 0.15);       // SE(2) metres
    max_speed_ = declare("max_speed", 0.4);             // m/s of the body's farthest point
    max_wz_ = declare("max_angular_speed", 0.5);        // rad/s
    min_speed_ = declare("min_speed", 0.03);            // floor so the goal is reached
    decel_ = declare("decel", 0.3);                     // m/s^2, sqrt(2 a d) approach
    near_speed_ = declare("near_obstacle_speed", 0.15); // m/s of the farthest point
    // Outline cost at which near_obstacle_speed applies. INSCRIBED (253) means
    // "within the inscribed radius" -- which is 0 for a footprint whose origin
    // is cut into its outline (an open box, robochief_formation's
    // frame_footprint), so lower costs map to a distance via the inflation
    // curve: 252 * exp(-cost_scaling * (d - inscribed)).
    near_cost_ = declare("near_obstacle_cost", nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
    yaw_radius_ = declare("yaw_radius", 0.0);           // <=0: footprint circumscribed radius
    transform_tolerance_ = declare("transform_tolerance", 0.3);
    // Footprint for the commanded-motion collision check; empty = the
    // costmap's. Set it to the UNPADDED body when the costmap footprint is
    // padded: the padding is the planner's margin, and Smac spends part of it
    // on its own heading quantisation (it checks each pose at the nearest of
    // 32 headings -- 5.6 deg is 14 cm at the tip of a 1.45 m body). Checking
    // execution against the padded outline then reported "collisions" on a
    // plan whose real clearance was >= 4 cm, and the forced replan mid-hook
    // failed (Smac: start in lethal space).
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".collision_footprint", rclcpp::ParameterValue(std::string("")));
    const auto fp_str = node->get_parameter(name + ".collision_footprint").as_string();
    if (!fp_str.empty() && fp_str != "[]" &&
      !nav2_costmap_2d::makeFootprintFromString(fp_str, collision_footprint_))
    {
      throw std::runtime_error("SE2PathTracker: bad collision_footprint " + fp_str);
    }
    base_max_speed_ = max_speed_;

    if (yaw_radius_ <= 0.0) {
      for (const auto & p : costmap_ros_->getRobotFootprint()) {
        yaw_radius_ = std::max(yaw_radius_, std::hypot(p.x, p.y));
      }
    }
    RCLCPP_INFO(
      logger_, "%s: SE2PathTracker, yaw radius %.2f m, max point speed %.2f m/s",
      name_.c_str(), yaw_radius_, max_speed_);
  }

  void cleanup() override {path_.clear();}
  void activate() override {}
  void deactivate() override {}

  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    if (limit <= 0.0 || (percentage && limit >= 100.0)) {
      max_speed_ = base_max_speed_;   // NO_SPEED_LIMIT
    } else {
      max_speed_ = percentage ? base_max_speed_ * limit / 100.0 : std::min(limit, base_max_speed_);
    }
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    // Into the costmap's frame once, here, rather than every cycle.
    const auto frame = costmap_ros_->getGlobalFrameID();
    path_.clear();
    for (const auto & ps : path.poses) {
      geometry_msgs::msg::PoseStamped in = ps, out;
      in.header.frame_id = path.header.frame_id;
      in.header.stamp = rclcpp::Time(0);   // latest; the map->map case is identity anyway
      if (!nav2_util::transformPoseInTargetFrame(in, out, *tf_, frame, transform_tolerance_)) {
        throw nav2_core::PlannerException("SE2PathTracker: cannot transform plan to " + frame);
      }
      path_.push_back({out.pose.position.x, out.pose.position.y, tf2::getYaw(out.pose.orientation)});
    }
    // Cumulative SE(2) arc length, for the lookahead and the approach profile.
    arc_.assign(path_.size(), 0.0);
    for (size_t i = 1; i < path_.size(); ++i) {
      arc_[i] = arc_[i - 1] + dist(path_[i - 1], path_[i]);
    }
    idx_ = 0;
    progress_ = 0.0;
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist &,
    nav2_core::GoalChecker *) override
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header = pose.header;
    if (path_.empty()) {
      return cmd;
    }
    const Pose2 r{pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation)};

    // Progress = the robot projected onto the path SEGMENTS, searched forward
    // from last time within a window, so a path that passes near itself (a
    // rotation in place, a U-turn) does not make it jump. Not the nearest
    // path POSE: a 14 deg in-place step of a 1.45 m body is 0.35 m of SE(2)
    // path, and with the target only lookahead past the nearest pose the
    // robot parked halfway through the step -- the target sat on it.
    const double window = progress_ + 2.0 * lookahead_ + 0.5;
    double best = 1e9;
    for (size_t i = idx_; i + 1 < path_.size() && arc_[i] <= window; ++i) {
      const Pose2 & a = path_[i], & b = path_[i + 1];
      // Euclidean in (x, y, R*yaw) for the projection; close enough to the
      // L1-style metric for picking a point on one short segment.
      const double vx = b.x - a.x, vy = b.y - a.y, vt = yaw_radius_ * wrap(b.yaw - a.yaw);
      const double wx = r.x - a.x, wy = r.y - a.y, wt = yaw_radius_ * wrap(r.yaw - a.yaw);
      const double vv = vx * vx + vy * vy + vt * vt;
      const double f = vv > 1e-12 ? std::clamp((wx * vx + wy * vy + wt * vt) / vv, 0.0, 1.0) : 0.0;
      const Pose2 p{a.x + f * vx, a.y + f * vy, a.yaw + f * wrap(b.yaw - a.yaw)};
      const double d = dist(r, p);
      if (d < best) {
        best = d;
        idx_ = i;
        progress_ = arc_[i] + f * (arc_[i + 1] - arc_[i]);
      }
    }
    const Pose2 g = interpolate(progress_ + lookahead_);

    // Steer straight at the lookahead pose in SE(2).
    const double ex = g.x - r.x, ey = g.y - r.y, eyaw = wrap(g.yaw - r.yaw);
    const double m = std::hypot(ex, ey) + yaw_radius_ * std::fabs(eyaw);
    if (m < 1e-4) {
      return cmd;
    }
    // Speed of the farthest footprint point: capped, and ramped down as
    // sqrt(2 a d) over what is left of the path plus the current error.
    const double remaining = std::max(0.0, arc_.back() - progress_ - lookahead_) + m;
    double s = std::min(max_speed_, std::sqrt(2.0 * decel_ * remaining));
    s = std::max(s, min_speed_);

    const auto footprint =
      collision_footprint_.empty() ? costmap_ros_->getRobotFootprint() : collision_footprint_;
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(
      costmap_ros_->getCostmap());
    if (checker.footprintCostAtPose(r.x, r.y, r.yaw, footprint) >= near_cost_) {
      s = std::min(s, near_speed_);
    }
    double k = s / m;                                  // uniform scale
    if (std::fabs(eyaw) * k > max_wz_) {k = max_wz_ / std::fabs(eyaw);}
    const double vx = ex * k, vy = ey * k, wz = eyaw * k;

    // Check the commanded motion, robot -> target, with the full footprint,
    // in steps of at most 2 cm of farthest-point travel.
    const int steps = std::max(1, static_cast<int>(std::ceil(m / 0.02)));
    for (int i = 1; i <= steps; ++i) {
      const double f = static_cast<double>(i) / steps;
      if (checker.footprintCostAtPose(r.x + f * ex, r.y + f * ey, r.yaw + f * eyaw, footprint) >=
        nav2_costmap_2d::LETHAL_OBSTACLE)
      {
        throw nav2_core::PlannerException(
                "SE2PathTracker: footprint collision on the way to the lookahead pose ("
                + std::to_string(f * m) + " m ahead); replanning");
      }
    }

    // World -> body frame.
    const double c = std::cos(r.yaw), sn = std::sin(r.yaw);
    cmd.twist.linear.x = c * vx + sn * vy;
    cmd.twist.linear.y = -sn * vx + c * vy;
    cmd.twist.angular.z = wz;
    return cmd;
  }

private:
  // Path pose at SE(2) arc length `at`, linearly interpolated (yaw the short way).
  Pose2 interpolate(double at) const
  {
    if (at >= arc_.back()) {return path_.back();}
    size_t i = idx_;
    while (i + 1 < path_.size() && arc_[i + 1] < at) {++i;}
    if (i + 1 >= path_.size()) {return path_.back();}
    const double seg = arc_[i + 1] - arc_[i];
    const double f = seg > 1e-9 ? (at - arc_[i]) / seg : 0.0;
    const Pose2 & a = path_[i], & b = path_[i + 1];
    return {a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), a.yaw + f * wrap(b.yaw - a.yaw)};
  }

  double dist(const Pose2 & a, const Pose2 & b) const
  {
    return std::hypot(a.x - b.x, a.y - b.y) + yaw_radius_ * std::fabs(wrap(a.yaw - b.yaw));
  }

  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("SE2PathTracker")};
  rclcpp::Clock::SharedPtr clock_;

  std::vector<geometry_msgs::msg::Point> collision_footprint_;
  std::vector<Pose2> path_;
  std::vector<double> arc_;
  size_t idx_{0};      // segment the robot projects onto
  double progress_{0.0}; // SE(2) arc length of that projection

  double lookahead_, max_speed_, base_max_speed_, max_wz_, min_speed_, decel_, near_speed_, near_cost_;
  double yaw_radius_, transform_tolerance_;
};

}  // namespace robochief_nav2_plugins

PLUGINLIB_EXPORT_CLASS(robochief_nav2_plugins::SE2PathTracker, nav2_core::Controller)
