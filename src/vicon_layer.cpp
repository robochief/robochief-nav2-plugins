// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// ViconLayer: a PointCloud2 of obstacle outlines from motion capture (outline z = 0 and interior fill z = 1, both obstacle)
// as LETHAL cells, replaced by every message: Vicon objects move, so nothing persists and no
// raytrace clearing is needed (the stock ObstacleLayer would keep old marks). A stale feed makes
// the layer not current and leaves the cells empty: callers can see it is blind.
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace robochief_nav2_plugins
{

class ViconLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("topic", rclcpp::ParameterValue(std::string("/vicon_obstacles")));
    declareParameter("stale", rclcpp::ParameterValue(0.5));
    node->get_parameter(name_ + ".enabled", enabled_);
    std::string topic;
    node->get_parameter(name_ + ".topic", topic);
    node->get_parameter(name_ + ".stale", stale_);
    clock_ = node->get_clock();
    sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
          std::vector<std::array<double, 2>> pts;
          for (sensor_msgs::PointCloud2ConstIterator<float> x(*m, "x"), y(*m, "y"); x != x.end(); ++x, ++y) {
            pts.push_back({*x, *y});
          }
          std::lock_guard<std::mutex> l(mu_);
          pts_.swap(pts);
          frame_ = m->header.frame_id;
          last_ = clock_->now().seconds();
        });
    current_ = false;
  }

  void updateBounds(double, double, double, double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    if (!enabled_) {return;}
    std::lock_guard<std::mutex> l(mu_);
    if (!frame_.empty() && frame_ != layered_costmap_->getGlobalFrameID()) {
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("ViconLayer"), *clock_, 5000, "cloud in %s, costmap in %s: ignored",
        frame_.c_str(), layered_costmap_->getGlobalFrameID().c_str());
      return;
    }
    const bool fresh = clock_->now().seconds() - last_ < stale_;
    if (!fresh && current_) {
      RCLCPP_WARN(rclcpp::get_logger("ViconLayer"), "no obstacle cloud for %.1f s: not current", stale_);
    }
    current_ = fresh;
    marked_ = fresh ? pts_ : std::vector<std::array<double, 2>>{};
    // Old and new marks both: the master grid is reset inside the bounds before updateCosts.
    for (const auto * v : {&prev_, &marked_}) {
      for (const auto & p : *v) {
        *min_x = std::min(*min_x, p[0]); *max_x = std::max(*max_x, p[0]);
        *min_y = std::min(*min_y, p[1]); *max_y = std::max(*max_y, p[1]);
      }
    }
    prev_ = marked_;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & grid, int, int, int, int) override
  {
    if (!enabled_) {return;}
    unsigned mx, my;
    for (const auto & p : marked_) {
      if (grid.worldToMap(p[0], p[1], mx, my)) {grid.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);}
    }
  }

  void reset() override {}
  bool isClearable() override {return false;}

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Clock::SharedPtr clock_;
  std::mutex mu_;
  std::vector<std::array<double, 2>> pts_, marked_, prev_;
  std::string frame_;
  double last_ = -1e9, stale_ = 0.5;
};

}  // namespace robochief_nav2_plugins

PLUGINLIB_EXPORT_CLASS(robochief_nav2_plugins::ViconLayer, nav2_costmap_2d::Layer)
