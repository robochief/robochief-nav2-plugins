# robochief_nav2_plugins

Nav2 plugins for robochief formations.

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

Used by `robochief_formation` (`formation_nav2.launch.py`, `formation_two_rooms.launch.py`).
ROS 2 Humble.
