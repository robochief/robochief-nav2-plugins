// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Coverage navigation: points published on `points` (RViz "Publish Point", /clicked_point) build a
// polygon in click order; a start pose on `coverage_start` (RViz "2D Pose Estimate") plans
// boustrophedon lanes along the start heading (coverage.hpp, cut by the map's obstacles) and drives
// them: NavigateToPose to the start, then FollowPath per run (the TrajectoryController re-times it),
// NavigateToPose between runs. A new start pose cancels and restarts; a point clicked after a start
// begins a new polygon. Publishes coverage_polygon and coverage_path (transient local).
#include <atomic>
#include <cmath>
#include <memory>
#include <mutex>
#include <thread>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robochief_nav2_plugins/coverage.hpp"
#include "robochief_nav2_plugins/distance_field.hpp"

using namespace std::chrono_literals;
using robochief_nav2_plugins::Pt;
using geometry_msgs::msg::PoseStamped;
using Nav = nav2_msgs::action::NavigateToPose;
using Follow = nav2_msgs::action::FollowPath;

class CoverageServer : public rclcpp::Node
{
public:
  CoverageServer()
  : Node("coverage_server")
  {
    spacing_ = declare_parameter("spacing", 0.6);        // m between lanes (tool width)
    margin_ = declare_parameter("margin", 0.3);          // m from the polygon edges
    // m from map obstacles: above the SplinePlanner's 0.445, so it can curve into a lane end in a corner
    clearance_ = declare_parameter("clearance", 0.5);
    turn_ = declare_parameter("turn", 0.3);  // m before a corner where its rounding starts
    frame_ = declare_parameter("frame", std::string("map"));
    const auto latched = rclcpp::QoS(1).transient_local();
    poly_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>("coverage_polygon", latched);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("coverage_path", latched);
    nav_ = rclcpp_action::create_client<Nav>(this, "navigate_to_pose");
    follow_ = rclcpp_action::create_client<Follow>(this, "follow_path");
    // map cells >= this are obstacles: 65 for a map_server map; 99 for a Nav2 costmap (inscribed + lethal)
    lethal_ = declare_parameter("lethal_threshold", 65);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      declare_parameter("map_topic", std::string("/map")), latched,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
        std::vector<unsigned char> g(m->data.size());
        for (size_t i = 0; i < g.size(); ++i) {g[i] = (m->data[i] < 0 || m->data[i] >= lethal_) ? 254 : 0;}
        std::lock_guard<std::mutex> lk(mu_);
        field_.compute(g.data(), m->info.width, m->info.height, m->info.resolution,
          m->info.origin.position.x, m->info.origin.position.y);
      });
    pt_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      declare_parameter("points_topic", std::string("/clicked_point")), 10,
      [this](geometry_msgs::msg::PointStamped::ConstSharedPtr p) {
        std::lock_guard<std::mutex> lk(mu_);
        if (started_) {poly_.clear(); started_ = false;}
        poly_.push_back({p->point.x, p->point.y});
        RCLCPP_INFO(get_logger(), "polygon point %zu: (%.2f, %.2f)", poly_.size(), p->point.x, p->point.y);
        publish_polygon();
      });
    start_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "coverage_start", 10, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
        PoseStamped s;
        s.header.frame_id = frame_;
        s.pose = m->pose.pose;
        start(s);
      });
  }

private:
  void publish_polygon()
  {
    geometry_msgs::msg::PolygonStamped m;
    m.header.frame_id = frame_;
    m.header.stamp = now();
    for (const Pt & p : poly_) {
      geometry_msgs::msg::Point32 q;
      q.x = p[0]; q.y = p[1];
      m.polygon.points.push_back(q);
    }
    poly_pub_->publish(m);
  }

  static double yaw_of(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }

  PoseStamped pose(const Pt & p, double yaw)
  {
    PoseStamped s;
    s.header.frame_id = frame_;
    s.header.stamp = now();
    s.pose.position.x = p[0];
    s.pose.position.y = p[1];
    s.pose.orientation.z = std::sin(yaw / 2);
    s.pose.orientation.w = std::cos(yaw / 2);
    return s;
  }

  // Dense path along a run (corners rounded, see coverage.hpp), headings along it.
  nav_msgs::msg::Path dense(const std::vector<Pt> & run)
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = frame_;
    path.header.stamp = now();
    const auto pts = robochief_nav2_plugins::round_corners(run, turn_, 0.05);
    for (size_t i = 0; i < pts.size(); ++i) {
      const Pt & a = pts[i > 0 && i + 1 == pts.size() ? i - 1 : i], & b = pts[i + 1 < pts.size() ? i + 1 : i];
      path.poses.push_back(pose(pts[i], std::atan2(b[1] - a[1], b[0] - a[0])));
    }
    return path;
  }

  void start(const PoseStamped & s)
  {
    std::vector<std::vector<Pt>> runs;
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (poly_.size() < 3) {
        RCLCPP_WARN(get_logger(), "coverage start ignored: %zu polygon points, need 3", poly_.size());
        return;
      }
      started_ = true;
      if (field_.empty()) {RCLCPP_WARN(get_logger(), "no map yet: lanes ignore obstacles");}
      auto is_free = [this](const Pt & p) {return field_.empty() || field_.at(p[0], p[1]) >= clearance_;};
      const auto t0 = std::chrono::steady_clock::now();
      runs = robochief_nav2_plugins::coverage_runs(poly_, {s.pose.position.x, s.pose.position.y},
          yaw_of(s.pose.orientation), spacing_, margin_, 0.05, is_free);
      double len = 0;
      for (const auto & r : runs) {for (size_t i = 0; i + 1 < r.size(); ++i) {len += std::hypot(r[i + 1][0] - r[i][0], r[i + 1][1] - r[i][1]);}}
      RCLCPP_INFO(get_logger(), "coverage: %zu-point polygon -> %zu runs, %.1f m of lanes, planned in %.1f ms",
        poly_.size(), runs.size(), len,
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    }
    nav_msgs::msg::Path all;
    all.header.frame_id = frame_;
    all.header.stamp = now();
    for (const auto & r : runs) {auto d = dense(r); all.poses.insert(all.poses.end(), d.poses.begin(), d.poses.end());}
    path_pub_->publish(all);
    if (runs.empty()) {RCLCPP_WARN(get_logger(), "coverage: no free lane in the polygon"); return;}
    const int gen = ++gen_;
    std::thread([this, s, runs, gen] {drive(s, runs, gen);}).detach();
  }

  // Runs a goal to the end; false on failure or when a newer coverage replaced this one.
  template<class A>
  bool exec(typename rclcpp_action::Client<A>::SharedPtr c, const typename A::Goal & g, int gen, const char * what)
  {
    if (!c->wait_for_action_server(5s)) {RCLCPP_ERROR(get_logger(), "%s: no action server", what); return false;}
    auto gh = c->async_send_goal(g).get();
    if (!gh) {RCLCPP_WARN(get_logger(), "%s: goal rejected", what); return false;}
    auto res = c->async_get_result(gh);
    while (res.wait_for(100ms) != std::future_status::ready) {
      if (gen != gen_ || !rclcpp::ok()) {c->async_cancel_goal(gh); return false;}
    }
    const bool ok = res.get().code == rclcpp_action::ResultCode::SUCCEEDED;
    if (!ok) {RCLCPP_WARN(get_logger(), "%s failed", what);}
    return ok;
  }

  void drive(const PoseStamped & s, const std::vector<std::vector<Pt>> & runs, int gen)
  {
    Nav::Goal to_start;
    to_start.pose = s;
    if (!exec<Nav>(nav_, to_start, gen, "navigate to start")) {return;}
    const auto t0 = now();
    size_t done = 0;
    for (size_t i = 0; i < runs.size() && gen == gen_; ++i) {
      const auto & r = runs[i];
      if (std::hypot(r[0][0] - s.pose.position.x, r[0][1] - s.pose.position.y) > 1e-6 || i > 0) {
        Nav::Goal g;
        g.pose = pose(r[0], std::atan2(r[1][1] - r[0][1], r[1][0] - r[0][0]));
        if (!exec<Nav>(nav_, g, gen, "navigate to run")) {continue;}
      }
      Follow::Goal f;
      f.path = dense(r);
      f.controller_id = "FollowPath";
      // A failed run is skipped, not retried; re-enter it from where it stopped if needed.
      if (exec<Follow>(follow_, f, gen, "follow run")) {++done;}
      RCLCPP_INFO(get_logger(), "coverage run %zu/%zu done", i + 1, runs.size());
    }
    if (gen == gen_) {
      RCLCPP_INFO(get_logger(), "coverage finished: %zu/%zu runs in %.1f s", done, runs.size(), (now() - t0).seconds());
    }
  }

  double spacing_, margin_, clearance_, turn_;
  int64_t lethal_ = 65;
  std::string frame_;
  std::mutex mu_;
  std::vector<Pt> poly_;
  bool started_ = false;
  std::atomic<int> gen_{0};
  robochief_nav2_plugins::DistanceField field_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr poly_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp_action::Client<Nav>::SharedPtr nav_;
  rclcpp_action::Client<Follow>::SharedPtr follow_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr pt_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr start_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CoverageServer>());
  rclcpp::shutdown();
  return 0;
}
