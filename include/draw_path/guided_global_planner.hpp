#ifndef DRAW_PATH__GUIDED_GLOBAL_PLANNER_HPP_
#define DRAW_PATH__GUIDED_GLOBAL_PLANNER_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace draw_path
{

class GuidedGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  GuidedGlobalPlanner() = default;
  ~GuidedGlobalPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  struct Route
  {
    std::string frame_id;
    std::vector<geometry_msgs::msg::Point> points;
  };

  struct Projection
  {
    std::size_t segment{0};
    double fraction{0.0};
    double distance{0.0};
    geometry_msgs::msg::Point point;
  };

  void route_callback(const nav_msgs::msg::Path::SharedPtr route);
  std::optional<Route> route_snapshot() const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("guided_global_planner")};
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr route_subscription_;
  mutable std::mutex route_mutex_;
  std::optional<Route> route_;

  double goal_tolerance_{0.30};
  double maximum_start_connection_{0.75};
  double resample_spacing_{0.05};
  int maximum_allowed_cost_{252};
  bool check_costmap_{true};
};

}  // namespace draw_path

#endif  // DRAW_PATH__GUIDED_GLOBAL_PLANNER_HPP_
