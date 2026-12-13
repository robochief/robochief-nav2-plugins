# robochief_nav2_plugins

Nav2 plugins for RoboChief, a holonomic robot with three omni wheels, and for groups of them carrying a load
together (ROS 2 Humble).

| Plugin | Type | Purpose |
|---|---|---|
| `SE2PathTracker` | controller | large holonomic bodies: tracks x, y and yaw along a Smac lattice path |
| `TrajectoryController` | controller | single robots: time-optimised trajectories with obstacle avoidance |
| `SplinePlanner` | global planner | A* with exact clearance, smoothed into a spline |
| `ViconLayer` | costmap layer | obstacles from a motion capture system |
| `coverage_server` | node | coverage of a clicked polygon from a start pose |
| `robochief_docking_bt_nodes` | behaviour tree nodes | docking to an AprilTag and waypoint updates |

## Use

[robochief-nav2](https://github.com/robochief/robochief-nav2) includes this repository as a submodule and provides a
complete configuration and a simulation. To use the plugins on their own:

```bash
cd ~/robochief_ws/src && git clone https://github.com/robochief/robochief-nav2-plugins.git
cd .. && rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select robochief_nav2_plugins --cmake-args -DCMAKE_BUILD_TYPE=Release
```

The trajectory limits include the wheel speeds. `WHEEL_RADIUS` and `BASE_RADIUS` in `trajectory.hpp` must match
your robot.

## SE2PathTracker (`robochief_nav2_plugins::SE2PathTracker`, nav2_core::Controller)

Tracks a path in x, y **and yaw** for a holonomic body whose heading matters
as much as its position: a formation carrying a payload along a Smac lattice
path, where the path is only collision-free at the headings it was planned
with. MPPI / RPP / DWB treat the path heading as a hint.

- Progress: the robot projected onto the path segments, measured in an SE(2) metric
  `|dxy| + R·|dyaw|`, where R is the footprint's circumscribed radius.
- Steers straight at the path pose `lookahead_dist` ahead and scales the twist
  uniformly: never clipped per axis, so the motion stays on the planned SE(2) direction.
- Slows to `near_obstacle_speed` while the footprint outline's cost is at least `near_obstacle_cost`.
- Checks the commanded motion against `collision_footprint` (the unpadded body;
  empty = the costmap footprint) and throws a `PlannerException` on a real
  collision, so the behaviour tree can replan.

| parameter | default | |
|---|---|---|
| `lookahead_dist` | 0.15 | SE(2) m |
| `max_speed` | 0.4 | m/s of the body's farthest point |
| `max_angular_speed` | 0.5 | rad/s |
| `min_speed` | 0.03 | floor so the goal is reached |
| `decel` | 0.3 | m/s², sqrt(2·a·d) approach |
| `near_obstacle_speed` / `near_obstacle_cost` | 0.15 / 253 | slow-down near walls |
| `yaw_radius` | 0 | ≤ 0: footprint circumscribed radius |
| `collision_footprint` | "" | footprint string for the collision check |

## TrajectoryController (`robochief_nav2_plugins::TrajectoryController`, nav2_core::Controller)

Re-times a path under the limits of the robot and tracks it with feedforward and feedback.

- `setPlan` simplifies the path (Douglas-Peucker, `simplify_tolerance`) to waypoints and re-times it
  under the robot's limits: centripetal Catmull-Rom, heading spline, speed caps from v / grip / yaw rate
  / yaw acceleration / every wheel, jerk box filter. See `src/trajectory.cpp`.
- A new path while driving continues from the reference's pose and speed, so a route that grows
  (order updates from a fleet manager) does not make the reference jump.
- `computeVelocityCommands`: world-frame `vel_ff_scale·v + accel_ff_tau·a + kp_pos·e`, heading
  `wz + kp_heading·e_yaw`. The error is taken against the reference at the pose's stamp (localization delay).
- Avoidance (`swerve.hpp`): where the path ahead comes within `stop_clearance` of a lethal cell (exact
  distance field), the reference is shifted sideways by a smooth bump (the robot strafes, heading
  unchanged). Candidate offsets are checked against the distance field, walls included; the smallest
  one that keeps the speed wins and is kept while it fits. Speed: clearance on the swerved part must
  be `min + gain * v`, lateral acceleration under `swerve_lateral_acc`, braking to every such limit
  ahead. Nothing fits: the reference brakes before the obstacle (fed forward). `test/swerve_test.cpp`.
  Blocked for `block_timeout`, a tracking error above `max_tracking_error`, or not settled within
  `settle_time` throws `PlannerException`, so the behaviour tree can re-plan.

| parameter | default | |
|---|---|---|
| `max_linear_vel` / `max_linear_acc` / `max_linear_dec` | 2.0 / 3.0 / 0 | m/s, m/s², 0 = acc |
| `max_angular_vel` / `max_angular_acc` | 3.0 / 6.0 | rad/s, rad/s² |
| `max_wheel_vel` | 150 | rad/s |
| `jerk_smooth` | 0.15 | s box filter on the speed |
| `kp_pos` / `kp_heading` | 1.5 / 2.0 | |
| `vel_ff_scale` / `accel_ff_tau` | 1.0 / 0.25 | |
| `max_tracking_error` / `settle_time` | 0.5 / 2.0 | m, s |
| `simplify_tolerance` | 0.02 | m |
| `fixed_headings` | [] | rad; holonomic: hold the one nearest the heading at the plan's start and strafe (e.g. `[0, 3.1416]`). Empty = face along the path, goal yaw at the end. Set the goal checker's `yaw_goal_tolerance` wide when used. |
| `stop_clearance` / `brake_buffer` / `block_timeout` | 0.37 / 0.15 / 5.0 | m, m, s |
| `swerve_max_offset` | 1.0 | m sideways at most (fleet: half a grid cell); 0 = only slow down |
| `swerve_clearance_min` / `_gain` / `_max` | 0.5 / 0.1 / 1.0 | clearance kept while swerving: min + gain * v, at most max (m, s, m) |
| `swerve_lateral_acc` / `swerve_offset_step` | 2.5 / 0.1 | m/s², m |

Wheel geometry (`WHEEL_RADIUS`, `BASE_RADIUS`) is fixed in `trajectory.hpp` and must match
`robochief-ros2-control`'s `controllers.yaml`.

## SplinePlanner (`robochief_nav2_plugins::SplinePlanner`, nav2_core::GlobalPlanner)

A* over the costmap cells against an exact distance field,
line-of-sight pruning, then the trajectory spline through the route, checked for clearance with
midpoints added where it cuts a corner. The result is the dense spline with headings.
Parameters: `clearance` 0.445, `wall` 0.3 (from the costmap edge), `escape_min` 0.30 / `escape_radius`
1.0 (a start that is slightly too close may leave), `spline_slack` 0.03, `output_spacing` 0.05, and
the same limits as the controller (they only shape the corners).

## ViconLayer (`robochief_nav2_plugins::ViconLayer`, nav2_costmap_2d::Layer)

A `PointCloud2` of motion capture obstacles (`topic`, default `/vicon_obstacles`; outline and interior fill)
as lethal cells, replaced on every message. No persistence and no raytrace clearing: the objects move.
No message for `stale` s (0.5) makes the layer not current.

## coverage_server (node)

Boustrophedon coverage of a polygon, in the spirit of opennav_coverage / Fields2Cover but without
their dependencies, on Humble, map-aware and starting where you say.

- Points on `points_topic` (`/clicked_point`, RViz "Publish Point") build the polygon in click order
  (non-convex is fine; don't cross the edges). A point clicked after a start begins a new polygon.
- A pose on `coverage_start` (PoseWithCovarianceStamped, RViz "2D Pose Estimate") plans lanes parallel
  to its heading, `spacing` apart, `margin` inside the polygon, cut where the map (`map_topic`, `/map`)
  is closer than `clearance`. Lanes are swept from the side nearest the start, alternating, with
  rounded turns (`turn`). Lane pieces joined by a free straight line form one run.
- Drives it: NavigateToPose to the start, FollowPath (TrajectoryController) per run, NavigateToPose
  between runs (around obstacles that split the polygon). A new start cancels and restarts.
- Publishes `coverage_polygon` and `coverage_path` (transient local).

| parameter | default | |
|---|---|---|
| `spacing` | 0.6 | m between lanes (tool width) |
| `margin` | 0.3 | m from the polygon edges |
| `clearance` | 0.5 | m from map obstacles; above SplinePlanner's 0.445 so it can reach lane ends in corners |
| `turn` | 0.3 | m before a corner where its rounding starts |

Limits: a band up to one `spacing` wide along obstacles is not swept (no contour pass), lanes an
obstacle splits each make a navigated jump around it (no cell decomposition), only the static map
is checked (not Vicon obstacles), and a failed run is skipped. `test/coverage_test.cpp` checks the
lane planner (`coverage_test`).

## RoboChief repositories

| Repository | Contents |
|---|---|
| [robochief-ros2-control](https://github.com/robochief/robochief-ros2-control) | Hardware interface, drive controller and robot bringup |
| [robochief-description](https://github.com/robochief/robochief-description) | URDF and meshes |
| [robochief-gazebo](https://github.com/robochief/robochief-gazebo) | Gazebo Classic simulation |
| [robochief-nav2](https://github.com/robochief/robochief-nav2) | Nav2 bringup, docking, RViz panel |
| [robochief-nav2-plugins](https://github.com/robochief/robochief-nav2-plugins) | Nav2 controller, planner and costmap plugins |

Project page: [robochief.github.io](https://robochief.github.io)

## License

Copyright 2026 TU Dortmund University. Licensed under the [Apache License 2.0](LICENSE).
