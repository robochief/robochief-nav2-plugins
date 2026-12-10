// TrajectoryController: wp_follower's executor as a nav2_core::Controller.
//
// setPlan: the path (any planner's) is simplified to waypoints and re-timed under the robot's
// limits (trajectory.cpp = path_trajectory.py), starting from the robot's pose and current speed.
// computeVelocityCommands: world-frame feedforward (vel_ff_scale * v + accel_ff_tau * a) plus
// P on position and heading against the reference P(t), as wp_follower._control_loop.
//
// Avoidance (replaces the VFH push): the reference clock slows instead of the robot swerving.
// The reference path ahead is checked against the costmap's exact distance field; where it comes
// closer than stop_clearance to a lethal cell, the reference may only move as fast as it could
// still brake before that point (sqrt(2 a_dec s)). The clock rate is that over the planned
// speed, so the hold-back scales with speed and the robot never leaves the planned path. Blocked
// for block_timeout -> exception, so the BT replans around the obstacle (the planner sees it too).
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "robochief_nav2_plugins/distance_field.hpp"
#include "robochief_nav2_plugins/trajectory.hpp"

namespace robochief_nav2_plugins
{
namespace
{
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}
}

class TrajectoryController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    name_ = name;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    auto d = [&](const std::string & p, double v) {
        nav2_util::declare_parameter_if_not_declared(node, name + "." + p, rclcpp::ParameterValue(v));
        return node->get_parameter(name + "." + p).as_double();
      };
    // Defaults = wp_follower's.
    lim_.v_max = d("max_linear_vel", 2.0);
    lim_.a_max = d("max_linear_acc", 3.0);
    lim_.a_dec = d("max_linear_dec", 0.0);
    lim_.w_max = d("max_angular_vel", 3.0);
    lim_.alpha_max = d("max_angular_acc", 6.0);
    lim_.wheel_max = d("max_wheel_vel", 150.0);
    lim_.smooth = d("jerk_smooth", 0.15);
    kp_pos_ = d("kp_pos", 1.5);
    kp_hdg_ = d("kp_heading", 2.0);
    ff_v_ = d("vel_ff_scale", 1.0);
    ff_tau_ = d("accel_ff_tau", 0.25);
    max_err_ = d("max_tracking_error", 0.5);
    settle_ = d("settle_time", 2.0);
    simplify_tol_ = d("simplify_tolerance", 0.02);
    stop_clear_ = d("stop_clearance", 0.37);     // robot_radius 0.25 + margin 0.12, as the VFH avoider
    brake_buffer_ = d("brake_buffer", 0.15);     // m short of the blocked point the reference stops
    lookahead_t_ = d("avoid_horizon", 3.0);      // s of reference checked ahead
    block_timeout_ = d("block_timeout", 5.0);
    transform_tolerance_ = d("transform_tolerance", 0.3);
    // Holonomic: hold one of these headings (rad) the whole way and strafe, instead of facing along
    // the path; the one nearest the heading at the start of the plan. Empty = face along the path.
    nav2_util::declare_parameter_if_not_declared(node, name + ".fixed_headings",
      rclcpp::ParameterValue(std::vector<double>{}));
    fixed_headings_ = node->get_parameter(name + ".fixed_headings").as_double_array();
    base_v_max_ = lim_.v_max;
    pub_ref_ = node->create_publisher<geometry_msgs::msg::PoseStamped>("~/reference", 1);
    pub_traj_ = node->create_publisher<nav_msgs::msg::Path>("~/trajectory", rclcpp::QoS(1).transient_local());
    RCLCPP_INFO(logger_, "%s: TrajectoryController v %.2f a %.2f kp %.2f/%.2f", name_.c_str(),
      lim_.v_max, lim_.a_max, kp_pos_, kp_hdg_);
  }

  void cleanup() override {traj_ = Trajectory();}
  void activate() override {pub_ref_->on_activate(); pub_traj_->on_activate();}
  void deactivate() override {pub_ref_->on_deactivate(); pub_traj_->on_deactivate();}

  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    lim_.v_max = (limit <= 0.0 || (percentage && limit >= 100.0)) ? base_v_max_ :
      percentage ? base_v_max_ * limit / 100.0 : std::min(limit, base_v_max_);
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (path.poses.empty()) {throw nav2_core::PlannerException("TrajectoryController: empty path");}
    const auto frame = costmap_ros_->getGlobalFrameID();
    std::vector<std::array<double, 2>> pts;
    double goal_yaw = 0.0;
    for (const auto & ps : path.poses) {
      geometry_msgs::msg::PoseStamped in = ps, out;
      in.header.frame_id = path.header.frame_id;
      in.header.stamp = rclcpp::Time(0);
      if (!nav2_util::transformPoseInTargetFrame(in, out, *tf_, frame, transform_tolerance_)) {
        throw nav2_core::PlannerException("TrajectoryController: cannot transform plan to " + frame);
      }
      pts.push_back({out.pose.position.x, out.pose.position.y});
      goal_yaw = tf2::getYaw(out.pose.orientation);
    }
    geometry_msgs::msg::PoseStamped robot;
    if (!costmap_ros_->getRobotPose(robot)) {throw nav2_core::PlannerException("TrajectoryController: no robot pose");}
    double rx = robot.pose.position.x, ry = robot.pose.position.y, ryaw = tf2::getYaw(robot.pose.orientation);

    // Driving already (the FMS releasing more of the route, or a new goal): continue from where
    // the REFERENCE is, at its speed along the new path. Restarting from the robot's pose with
    // the commanded speed (ff + P) made the reference jump at every re-plan; at 4-5 m/s with a
    // re-plan every 0.2 s that summed to a 0.5 m tracking error abort (racetrack_2, sim02).
    double v0 = 0.0;
    if (started_ && !traj_.ts.empty() && t_ref_ < traj_.duration()) {
      Vec3 p, v, a;
      traj_.sample(t_ref_, p, v, a);
      if (std::hypot(p[0] - rx, p[1] - ry) < 0.3) {
        rx = p[0];
        ry = p[1];
        ryaw = p[2];
        v0 = -1.0;   // set below, along the new path's first leg
        last_v_ = {v[0] * rate_, v[1] * rate_};
      }
    }

    // Waypoints: start pose, then the simplified path (its first point is ~the robot; plan()
    // merges anything within MIN_SPACING), goal with the path's final yaw; intermediates NaN =
    // face along the path, as wp_follower's routes.
    const auto simp = simplify(pts, simplify_tol_);
    std::vector<Vec3> wps{{rx, ry, ryaw}};
    for (size_t i = 1; i < simp.size(); ++i) {wps.push_back({simp[i][0], simp[i][1], NAN});}
    if (simp.size() < 2) {wps.push_back({pts.back()[0], pts.back()[1], NAN});}
    wps.back()[2] = goal_yaw;
    if (!fixed_headings_.empty()) {
      double h = fixed_headings_[0];
      for (double f : fixed_headings_) {if (std::abs(wrap(f - ryaw)) < std::abs(wrap(h - ryaw))) {h = f;}}
      for (size_t i = 1; i < wps.size(); ++i) {wps[i][2] = h;}
      goal_yaw = h;
    }
    if (v0 < 0) {
      const double dx = wps[1][0] - rx, dy = wps[1][1] - ry, L = std::hypot(dx, dy);
      v0 = L > 1e-3 ? std::clamp((last_v_[0] * dx + last_v_[1] * dy) / L, 0.0, lim_.v_max) : 0.0;
    }
    const auto t0 = clock_->now();
    try {
      traj_ = plan(wps, lim_, v0);
    } catch (const PlanError & e) {
      // "already at the goal": nothing to drive, hold position until the goal checker agrees.
      traj_ = Trajectory();
      traj_.ts = {0.0};
      traj_.P = {{pts.back()[0], pts.back()[1], goal_yaw}};
      traj_.V = traj_.A = {{0, 0, 0}};
    }
    started_ = false;
    t_ref_ = 0.0;
    rate_ = 1.0;
    rate_dot_ = 0.0;
    blocked_since_ = -1.0;
    RCLCPP_INFO(logger_, "trajectory: %zu path poses -> %zu waypoints, %.2f s, v0 %.2f, planned in %.1f ms",
      pts.size(), wps.size(), traj_.duration(), v0, (clock_->now() - t0).seconds() * 1e3);
    publish_trajectory(frame);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist &, nav2_core::GoalChecker *) override
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.frame_id = costmap_ros_->getBaseFrameID();
    cmd.header.stamp = clock_->now();
    if (traj_.ts.empty()) {return cmd;}
    const double now = clock_->now().seconds();
    // The clock starts at the first command, not at setPlan: no "start already passed".
    if (!started_) {started_ = true; t_wall_ = now; t_ref_ = 0.0;}
    const double dt = std::clamp(now - t_wall_, 0.0, 0.2);
    t_wall_ = now;

    // Avoidance: how fast may the reference clock run? Rate 1 = as planned.
    // Rate limited to what the robot can brake (1.5 a_max, emergency) and accelerate: a late detection then
    // stops the reference a bit later instead of freezing it under a robot at full speed.
    double rate = clock_rate();
    {
      Vec3 p0, v0, a0;
      traj_.sample(t_ref_, p0, v0, a0);
      const double vp = std::hypot(v0[0], v0[1]);
      // Speeding back up only at a_max, too, or the reference runs off from a robot that is still slow.
      if (vp > 0.05) {rate = std::clamp(rate, rate_ - 1.5 * lim_.a_max / vp * dt, rate_ + lim_.a_max / vp * dt);}
    }
    // d(rate)/dt, filtered: the hold-back's own deceleration, fed forward below.
    rate_dot_ = 0.7 * rate_dot_ + 0.3 * (dt > 1e-4 ? (rate - rate_) / dt : 0.0);
    rate_ = rate;
    t_ref_ += rate * dt;
    const double T = traj_.duration();
    if (rate < 0.05 && t_ref_ < T) {
      if (blocked_since_ < 0) {blocked_since_ = now;}
      RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000, "path ahead blocked: holding the reference");
      if (now - blocked_since_ > block_timeout_) {
        traj_ = Trajectory();
      throw nav2_core::PlannerException("TrajectoryController: blocked for " + std::to_string(block_timeout_) + " s");
      }
    } else {
      blocked_since_ = -1.0;
    }

    Vec3 ref, vel, acc;
    traj_.sample(t_ref_, ref, vel, acc);
    if (t_ref_ >= T) {vel = acc = {0, 0, 0};}   // at rest past the end (see wp_follower: no braking ff)
    // Compare the pose with where the reference was at the pose's stamp (Vicon delay).
    double t_pose = t_ref_;
    const rclcpp::Time ps(pose.header.stamp, clock_->get_clock_type());
    if (ps.nanoseconds() > 0) {t_pose = std::min(t_ref_, t_ref_ - rate * std::max(0.0, now - ps.seconds()));}
    Vec3 rp, rv, ra;
    traj_.sample(t_pose, rp, rv, ra);
    const double x = pose.pose.position.x, y = pose.pose.position.y, yaw = tf2::getYaw(pose.pose.orientation);
    const double ex = rp[0] - x, ey = rp[1] - y, eyaw = wrap(rp[2] - yaw), err = std::hypot(ex, ey);
    if (err > max_err_) {
      traj_ = Trajectory();
      throw nav2_core::PlannerException("TrajectoryController: tracking error " + std::to_string(err) + " m");
    }
    if (t_ref_ >= T + settle_) {
      traj_ = Trajectory();
      throw nav2_core::PlannerException("TrajectoryController: goal not settled, " + std::to_string(err) + " m");
    }
    // Feedforward of the slowed reference: v_eff = v(tau) r, a_eff = a(tau) r^2 + v(tau) dr/dt.
    const double s = rate;
    const double vx_w = ff_v_ * vel[0] * s + ff_tau_ * (acc[0] * s * s + vel[0] * rate_dot_) + kp_pos_ * ex;
    const double vy_w = ff_v_ * vel[1] * s + ff_tau_ * (acc[1] * s * s + vel[1] * rate_dot_) + kp_pos_ * ey;
    const double c = std::cos(yaw), sn = std::sin(yaw);
    cmd.twist.linear.x = c * vx_w + sn * vy_w;
    cmd.twist.linear.y = -sn * vx_w + c * vy_w;
    cmd.twist.angular.z = vel[2] * s + kp_hdg_ * eyaw;

    geometry_msgs::msg::PoseStamped r;
    r.header.frame_id = costmap_ros_->getGlobalFrameID();
    r.header.stamp = cmd.header.stamp;
    r.pose.position.x = ref[0];
    r.pose.position.y = ref[1];
    tf2::Quaternion q;
    q.setRPY(0, 0, ref[2]);
    r.pose.orientation = tf2::toMsg(q);
    pub_ref_->publish(r);
    return cmd;
  }

private:
  // Clock rate in [0, 1]: walk the reference ahead over avoid_horizon; at the first point with
  // clearance < stop_clearance, allow speed sqrt(2 a (s - buffer)) where s is the path distance
  // from the current reference to it.
  double clock_rate()
  {
    auto * cm = costmap_ros_->getCostmap();
    {
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*cm->getMutex());
      df_.compute(cm->getCharMap(), cm->getSizeInCellsX(), cm->getSizeInCellsY(), cm->getResolution(),
        cm->getOriginX(), cm->getOriginY());
    }
    if (!df_.any_obstacle()) {return 1.0;}
    const double T = traj_.duration();
    const double a = lim_.a_dec > 0 ? lim_.a_dec : lim_.a_max;
    Vec3 p, v, acc, prev;
    traj_.sample(t_ref_, prev, v, acc);
    const double v_plan = std::hypot(v[0], v[1]);
    // Already inside the margin at the reference (e.g. starting next to something): only a
    // point further in counts, so the robot may drive out but not deeper.
    const double here = df_.at(prev[0], prev[1], 1e6);
    double s = 0.0;
    for (double t = t_ref_ + 0.05; t <= std::min(T, t_ref_ + lookahead_t_) + 1e-9; t += 0.05) {
      traj_.sample(t, p, v, acc);
      s += std::hypot(p[0] - prev[0], p[1] - prev[1]);
      prev = p;
      const double dd = df_.at(p[0], p[1], 1e6);
      if (dd < stop_clear_ && dd < here - 0.01) {
        const double v_ok = std::sqrt(2.0 * 0.8 * a *   // 0.8: margin for the drive's lag
           std::max(s - brake_buffer_, 0.0));
        return v_plan < 1e-3 ? (v_ok > 0.05 ? 1.0 : 0.0) : std::clamp(v_ok / v_plan, 0.0, 1.0);
      }
    }
    return 1.0;
  }

  void publish_trajectory(const std::string & frame)
  {
    nav_msgs::msg::Path m;
    m.header.frame_id = frame;
    m.header.stamp = clock_->now();
    for (size_t i = 0; i < traj_.ts.size(); i += 4) {   // every 20 ms
      geometry_msgs::msg::PoseStamped p;
      p.header = m.header;
      p.pose.position.x = traj_.P[i][0];
      p.pose.position.y = traj_.P[i][1];
      p.pose.position.z = std::hypot(traj_.V[i][0], traj_.V[i][1]);   // speed, for plots
      tf2::Quaternion q;
      q.setRPY(0, 0, traj_.P[i][2]);
      p.pose.orientation = tf2::toMsg(q);
      m.poses.push_back(p);
    }
    pub_traj_->publish(m);
  }

  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("TrajectoryController")};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_ref_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr pub_traj_;
  Limits lim_;
  double base_v_max_, kp_pos_, kp_hdg_, ff_v_, ff_tau_, max_err_, settle_, simplify_tol_;
  std::vector<double> fixed_headings_;
  double stop_clear_, brake_buffer_, lookahead_t_, block_timeout_, transform_tolerance_;
  Trajectory traj_;
  DistanceField df_;
  bool started_ = false;
  double t_wall_ = 0.0, t_ref_ = 0.0, blocked_since_ = -1.0, rate_ = 1.0, rate_dot_ = 0.0;
  std::array<double, 2> last_v_{0, 0};
};

}  // namespace robochief_nav2_plugins

PLUGINLIB_EXPORT_CLASS(robochief_nav2_plugins::TrajectoryController, nav2_core::Controller)
