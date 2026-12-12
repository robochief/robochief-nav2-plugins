// TrajectoryController: wp_follower's executor as a nav2_core::Controller.
//
// setPlan: the path (any planner's) is simplified to waypoints and re-timed under the robot's
// limits (trajectory.cpp = path_trajectory.py), starting from the robot's pose and current speed.
// computeVelocityCommands: world-frame feedforward (vel_ff_scale * v + accel_ff_tau * a) plus
// P on position and heading against the reference P(t), as wp_follower._control_loop.
//
// Avoidance (swerve.hpp): where the path ahead comes closer than stop_clearance to a lethal cell
// of the costmap's exact distance field, the reference is shifted sideways by a smooth bump (at
// most swerve_max_offset; the robot strafes, heading unchanged) that keeps the speed-dependent
// clearance, and the reference clock slows to what that pass allows. No bump fits: the
// reference may only move as fast as it can still brake before the obstacle (the hold-back;
// swerve_max_offset 0 = only that). Blocked for block_timeout -> exception, so the BT replans.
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
#include "robochief_nav2_plugins/swerve.hpp"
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
    block_timeout_ = d("block_timeout", 5.0);
    transform_tolerance_ = d("transform_tolerance", 0.3);
    // Holonomic: hold one of these headings (rad) the whole way and strafe, instead of facing along
    // the path; the one nearest the heading at the start of the plan. Empty = face along the path.
    nav2_util::declare_parameter_if_not_declared(node, name + ".fixed_headings",
      rclcpp::ParameterValue(std::vector<double>{}));
    fixed_headings_ = node->get_parameter(name + ".fixed_headings").as_double_array();
    swerve_.p.max_offset = d("swerve_max_offset", 1.0);       // m; fleet: half a grid cell
    swerve_.p.offset_step = d("swerve_offset_step", 0.1);
    swerve_.p.clear_min = d("swerve_clearance_min", 0.5);     // m at standstill ...
    swerve_.p.clear_gain = d("swerve_clearance_gain", 0.1);   // ... + this * v ...
    swerve_.p.clear_max = d("swerve_clearance_max", 1.0);     // ... up to this
    swerve_.p.lateral_acc = d("swerve_lateral_acc", 2.5);
    swerve_.p.stop_clear = stop_clear_;
    swerve_.p.brake_buffer = brake_buffer_;
    swerve_.p.brake_acc = 0.8 * (lim_.a_dec > 0 ? lim_.a_dec : lim_.a_max);   // 0.8: margin for the drive's lag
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
    // Further than 0.3 m from it (but driving: last command just now, not an aborted run's leftover):
    // from the robot's pose, still at that speed. v0 = 0 there was a full brake on a straight at
    // 3 m/s and then a tracking error abort (FMS sim at 5 m/s, 2026-12-12).
    if (started_ && !traj_.ts.empty() && t_ref_ < traj_.duration() && clock_->now().seconds() - t_wall_ < 0.5) {
      Vec3 p, v, a;
      traj_.sample(t_ref_, p, v, a);
      offset(t_ref_, p, v, a);
      if (std::hypot(p[0] - rx, p[1] - ry) < 0.3) {
        rx = p[0];
        ry = p[1];
        ryaw = p[2];
      }
      v0 = -1.0;   // set below, along the new path's first leg
      last_v_ = {v[0] * rate_, v[1] * rate_};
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
    S_.assign(traj_.ts.size(), 0.0);
    for (size_t i = 1; i < traj_.ts.size(); ++i) {
      S_[i] = S_[i - 1] + std::hypot(traj_.P[i][0] - traj_.P[i - 1][0], traj_.P[i][1] - traj_.P[i - 1][1]);
    }
    swerve_.reset();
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
    // The swerve: shifted reference, its sideways speed and accel added to vel and acc.
    offset(t_ref_, ref, vel, acc);
    // Compare the pose with where the reference was at the pose's stamp (Vicon delay).
    double t_pose = t_ref_;
    const rclcpp::Time ps(pose.header.stamp, clock_->get_clock_type());
    if (ps.nanoseconds() > 0) {t_pose = std::min(t_ref_, t_ref_ - rate * std::max(0.0, now - ps.seconds()));}
    Vec3 rp, rv, ra;
    traj_.sample(t_pose, rp, rv, ra);
    offset(t_pose, rp, rv, ra);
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
  // Clock rate in [0, 1]: the swerve's speed cap for the reference now over the planned speed.
  double clock_rate()
  {
    auto * cm = costmap_ros_->getCostmap();
    {
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*cm->getMutex());
      df_.compute(cm->getCharMap(), cm->getSizeInCellsX(), cm->getSizeInCellsY(), cm->getResolution(),
        cm->getOriginX(), cm->getOriginY());
    }
    if (!df_.any_obstacle() || traj_.ts.size() < 2) {swerve_.reset(); return 1.0;}
    Vec3 p, v, a;
    traj_.sample(t_ref_, p, v, a);
    const double v_plan = std::hypot(v[0], v[1]), s_now = s_at(t_ref_);
    const double L = std::max(4.0, v_plan * v_plan / (2 * swerve_.p.brake_acc) + 3.0);
    std::vector<PathSample> ahead;
    auto push = [&](double s, const Vec3 & q, const Vec3 & qv) {
        const double sp = std::hypot(qv[0], qv[1]);
        if (sp > 1e-3) {n_ = {-qv[1] / sp, qv[0] / sp};}
        ahead.push_back({s, q[0], q[1], n_[0], n_[1], sp});
      };
    push(s_now, p, v);
    const double dt0 = traj_.ts[1] - traj_.ts[0];
    for (size_t i = static_cast<size_t>(t_ref_ / dt0) + 1; i < traj_.ts.size() && S_[i] <= s_now + L; ++i) {
      if (S_[i] - ahead.back().s >= 0.05) {push(S_[i], traj_.P[i], traj_.V[i]);}
    }
    const double cap = swerve_.update(ahead, [this](double x, double y) {return df_.at(x, y, 1e6);});
    if (swerve_.blocked) {RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000, "swerve: no offset fits, braking");}
    else if (!swerve_.bump.zero()) {
      RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000, "swerve: offset %.2f m, cap %.1f m/s", swerve_.bump.D,
        std::min(cap, 99.0));
    }
    return v_plan < 1e-3 ? (cap > 0.05 ? 1.0 : 0.0) : std::clamp(cap / v_plan, 0.0, 1.0);
  }

  // Arc length (m) along the trajectory at time t.
  double s_at(double t) const
  {
    if (S_.size() < 2) {return 0.0;}
    const double dt0 = traj_.ts[1] - traj_.ts[0], f = std::clamp(t, 0.0, traj_.duration()) / dt0;
    const size_t i = std::min(static_cast<size_t>(f), S_.size() - 2);
    return S_[i] + (f - i) * (S_[i + 1] - S_[i]);
  }

  // Shift a sampled reference by the swerve's offset along the path's left normal: p += d n,
  // v += d' |v| n, a += d'' |v|^2 n (per unit clock rate, scaled by the feedforward like the path's).
  void offset(double t, Vec3 & p, Vec3 & v, Vec3 & a) const
  {
    if (swerve_.bump.zero()) {return;}
    const double s = s_at(t), sp = std::hypot(v[0], v[1]);
    std::array<double, 2> n = n_;
    if (sp > 1e-3) {n = {-v[1] / sp, v[0] / sp};}
    const double d = swerve_.bump.d(s), d1 = swerve_.bump.d1(s) * sp, d2 = swerve_.bump.d2(s) * sp * sp;
    p[0] += d * n[0]; p[1] += d * n[1];
    v[0] += d1 * n[0]; v[1] += d1 * n[1];
    a[0] += d2 * n[0]; a[1] += d2 * n[1];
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
  double stop_clear_, brake_buffer_, block_timeout_, transform_tolerance_;
  Trajectory traj_;
  DistanceField df_;
  Swerve swerve_;
  std::vector<double> S_;            // arc length at each trajectory sample
  std::array<double, 2> n_{0, 1};    // last path normal (kept through standstill)
  bool started_ = false;
  double t_wall_ = 0.0, t_ref_ = 0.0, blocked_since_ = -1.0, rate_ = 1.0, rate_dot_ = 0.0;
  std::array<double, 2> last_v_{0, 0};
};

}  // namespace robochief_nav2_plugins

PLUGINLIB_EXPORT_CLASS(robochief_nav2_plugins::TrajectoryController, nav2_core::Controller)
