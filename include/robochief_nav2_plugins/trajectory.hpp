// Timed (x, y, yaw) trajectory through waypoints for the kiwi drive: a C++ port of
// robochief_ros2_control/scripts/path_trajectory.py (plan(), Trajectory). Same steps:
//   1. centripetal Catmull-Rom through the waypoints, resampled at uniform arc length
//   2. heading: waypoint yaws (NaN = along the path), clamped cubic spline over arc length
//   3. speed caps: v_max, lateral grip sqrt(a_max/kappa), w_max, alpha_max, wheel_max
//      (through the omni kinematics), forward/backward passes inside the grip circle
//   4. box filter of `smooth` s on the speed (jerk), caps eroded first
// Extension over the Python: v0 > 0 starts the profile at that speed along the path
// (re-timing a new plan while the robot is already moving).
#pragma once

#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace robochief_nav2_plugins
{

// Must match robochief_ros2_control config/controllers.yaml (omni_drive_controller).
constexpr double WHEEL_RADIUS = 0.0485;
constexpr double BASE_RADIUS = 0.165;
constexpr double DS = 0.01;            // path resolution, m
constexpr double DT = 0.005;           // output time resolution, s
constexpr double MIN_SPACING = 0.15;   // m, waypoints closer than this to the previous kept one merge
constexpr double EPS = 1e-9;

using Vec3 = std::array<double, 3>;

struct Limits
{
  double v_max = 2.0, a_max = 3.0, w_max = 3.0, alpha_max = 6.0, wheel_max = 150.0;
  double smooth = 0.15, a_dec = 0.0;   // a_dec: braking limit, 0 = a_max
};

struct Peaks {double v, a, w, alpha, wheel;};

class Trajectory
{
public:
  std::vector<double> ts;              // s, uniform DT
  std::vector<Vec3> P, V, A;           // [x, y, yaw] world frame
  std::vector<double> knots;           // time at each kept waypoint
  double duration() const {return ts.empty() ? 0.0 : ts.back();}
  // Linear interpolation, t clipped to [0, duration].
  void sample(double t, Vec3 & p, Vec3 & v, Vec3 & a) const;
  Peaks peaks() const;
};

class PlanError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// waypoints: first = current pose; yaw NaN = face along the path. Throws PlanError.
Trajectory plan(const std::vector<Vec3> & waypoints, const Limits & lim, double v0 = 0.0);

// Wheel angular speeds (rad/s) for a world-frame velocity at heading yaw.
std::array<double, 3> wheel_speeds(double vx_w, double vy_w, double wz, double yaw);

// Douglas-Peucker simplification of a dense polyline (keeps both ends): a planner's path -> waypoints.
std::vector<std::array<double, 2>> simplify(const std::vector<std::array<double, 2>> & pts, double tol);

}  // namespace robochief_nav2_plugins
