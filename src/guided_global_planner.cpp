#include "draw_path/guided_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace draw_path
{
namespace
{

double distance_2d(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

geometry_msgs::msg::Point interpolate(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  double fraction)
{
  geometry_msgs::msg::Point result;
  result.x = a.x + (b.x - a.x) * fraction;
  result.y = a.y + (b.y - a.y) * fraction;
  result.z = 0.0;
  return result;
}

double yaw(
  const geometry_msgs::msg::Point & from,
  const geometry_msgs::msg::Point & to)
{
  return std::atan2(to.y - from.y, to.x - from.x);
}

bool valid_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(norm) && norm > 1e-8;
}

}  // namespace

void GuidedGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  parent_ = parent;
  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  const auto node = parent_.lock();
  if (!node) {
    throw nav2_core::PlannerException("planner parent node expired");
  }
  logger_ = node->get_logger();

  goal_tolerance_ = node->declare_parameter<double>(
    name_ + ".goal_tolerance", goal_tolerance_);
  maximum_start_connection_ = node->declare_parameter<double>(
    name_ + ".maximum_start_connection", maximum_start_connection_);
  resample_spacing_ = node->declare_parameter<double>(
    name_ + ".resample_spacing", resample_spacing_);
  maximum_allowed_cost_ = node->declare_parameter<int>(
    name_ + ".maximum_allowed_cost", maximum_allowed_cost_);
  check_costmap_ = node->declare_parameter<bool>(
    name_ + ".check_costmap", check_costmap_);
  const std::string route_topic = node->declare_parameter<std::string>(
    name_ + ".route_topic", "/draw_path/active_route");

  if (goal_tolerance_ <= 0.0 || maximum_start_connection_ <= 0.0 ||
    resample_spacing_ <= 0.0)
  {
    throw nav2_core::PlannerException(
            "guided planner tolerances and spacing must be positive");
  }

  route_subscription_ = node->create_subscription<nav_msgs::msg::Path>(
    route_topic,
    rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
    std::bind(&GuidedGlobalPlanner::route_callback, this, std::placeholders::_1));
  RCLCPP_INFO(
    logger_, "guided planner '%s' listens on %s",
    name_.c_str(), route_topic.c_str());
}

void GuidedGlobalPlanner::cleanup()
{
  route_subscription_.reset();
  std::lock_guard<std::mutex> lock(route_mutex_);
  route_.reset();
}

void GuidedGlobalPlanner::activate() {}

void GuidedGlobalPlanner::deactivate() {}

void GuidedGlobalPlanner::route_callback(
  const nav_msgs::msg::Path::SharedPtr route)
{
  Route next;
  next.frame_id = route->header.frame_id;
  next.points.reserve(route->poses.size());
  for (const auto & pose : route->poses) {
    geometry_msgs::msg::Point point = pose.pose.position;
    point.z = 0.0;
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      RCLCPP_ERROR(logger_, "ignored active route containing non-finite points");
      return;
    }
    next.points.push_back(point);
  }
  if (next.frame_id.empty() || next.points.size() < 2) {
    RCLCPP_WARN(logger_, "ignored empty active route");
    return;
  }
  {
    std::lock_guard<std::mutex> lock(route_mutex_);
    route_ = std::move(next);
  }
  RCLCPP_INFO(logger_, "received active guide route");
}

std::optional<GuidedGlobalPlanner::Route>
GuidedGlobalPlanner::route_snapshot() const
{
  std::lock_guard<std::mutex> lock(route_mutex_);
  return route_;
}

nav_msgs::msg::Path GuidedGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  const auto check_cancel = [&cancel_checker]() {
      if (cancel_checker && cancel_checker()) {
        throw nav2_core::PlannerCancelled("guided planning was cancelled");
      }
    };
  const std::optional<Route> saved_route = route_snapshot();
  if (!saved_route) {
    throw nav2_core::PlannerException(
            "no active reference route; activate one in the Path Editor panel");
  }
  if (start.header.frame_id.empty() || goal.header.frame_id.empty()) {
    throw nav2_core::PlannerException("start or goal frame is empty");
  }
  if (start.header.frame_id != goal.header.frame_id) {
    throw nav2_core::PlannerException(
            "start and goal must be in the same planning frame");
  }

  std::vector<geometry_msgs::msg::Point> guide = saved_route->points;
  if (saved_route->frame_id != start.header.frame_id) {
    try {
      const auto transform = tf_->lookupTransform(
        start.header.frame_id, saved_route->frame_id, tf2::TimePointZero);
      geometry_msgs::msg::PointStamped source;
      geometry_msgs::msg::PointStamped transformed;
      source.header.frame_id = saved_route->frame_id;
      source.header.stamp = start.header.stamp;
      for (auto & point : guide) {
        source.point = point;
        tf2::doTransform(source, transformed, transform);
        point = transformed.point;
        point.z = 0.0;
      }
    } catch (const tf2::TransformException & exception) {
      throw nav2_core::PlannerException(
              std::string("cannot transform reference route: ") +
              exception.what());
    }
  }
  check_cancel();

  const auto & start_point = start.pose.position;
  const auto & goal_point = goal.pose.position;
  if (distance_2d(guide.back(), goal_point) > goal_tolerance_) {
    throw nav2_core::PlannerException(
            "goal does not match the active route endpoint");
  }

  Projection nearest;
  nearest.distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i + 1 < guide.size(); ++i) {
    const auto & a = guide[i];
    const auto & b = guide[i + 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double squared = dx * dx + dy * dy;
    if (squared < 1e-12) {
      continue;
    }
    const double fraction = std::clamp(
      ((start_point.x - a.x) * dx + (start_point.y - a.y) * dy) / squared,
      0.0, 1.0);
    geometry_msgs::msg::Point point = interpolate(a, b, fraction);
    const double candidate_distance = distance_2d(start_point, point);
    if (candidate_distance < nearest.distance) {
      nearest.segment = i;
      nearest.fraction = fraction;
      nearest.distance = candidate_distance;
      nearest.point = point;
    }
  }
  if (!std::isfinite(nearest.distance) ||
    nearest.distance > maximum_start_connection_)
  {
    throw nav2_core::PlannerException(
            "robot is too far from the active reference route");
  }
  check_cancel();

  std::vector<geometry_msgs::msg::Point> unsampled;
  unsampled.reserve(guide.size() - nearest.segment + 2);
  unsampled.push_back(start_point);
  if (distance_2d(start_point, nearest.point) > 1e-6) {
    unsampled.push_back(nearest.point);
  }
  for (std::size_t i = nearest.segment + 1; i < guide.size(); ++i) {
    if (distance_2d(unsampled.back(), guide[i]) > 1e-6) {
      unsampled.push_back(guide[i]);
    }
  }
  if (distance_2d(unsampled.back(), goal_point) > 1e-6) {
    unsampled.push_back(goal_point);
  }
  if (unsampled.size() < 2) {
    throw nav2_core::PlannerException("the robot is already at the route goal");
  }

  std::vector<geometry_msgs::msg::Point> dense;
  dense.push_back(unsampled.front());
  for (std::size_t i = 1; i < unsampled.size(); ++i) {
    const auto & a = unsampled[i - 1];
    const auto & b = unsampled[i];
    const double length = distance_2d(a, b);
    const std::size_t steps = std::max<std::size_t>(
      1, static_cast<std::size_t>(std::ceil(length / resample_spacing_)));
    for (std::size_t step = 1; step <= steps; ++step) {
      dense.push_back(interpolate(
        a, b, static_cast<double>(step) /
        static_cast<double>(steps)));
    }
  }
  check_cancel();

  if (check_costmap_) {
    const auto * costmap = costmap_ros_->getCostmap();
    if (!costmap) {
      throw nav2_core::PlannerException("costmap is not available");
    }
    // The first point is the robot's current pose. It is not checked because a
    // recovering robot may itself contribute to inflation around its footprint.
    for (std::size_t i = 1; i < dense.size(); ++i) {
      unsigned int cell_x = 0;
      unsigned int cell_y = 0;
      if (!costmap->worldToMap(dense[i].x, dense[i].y, cell_x, cell_y)) {
        throw nav2_core::PlannerException(
                "reference route leaves the global costmap");
      }
      const unsigned char cost = costmap->getCost(cell_x, cell_y);
      if (cost == nav2_costmap_2d::NO_INFORMATION ||
        static_cast<int>(cost) > maximum_allowed_cost_)
      {
        throw nav2_core::PlannerException(
                "reference route sample (" +
                std::to_string(dense[i].x) + ", " +
                std::to_string(dense[i].y) + ") has cost " +
                std::to_string(static_cast<int>(cost)) +
                ", above maximum_allowed_cost " +
                std::to_string(maximum_allowed_cost_));
      }
    }
  }

  nav_msgs::msg::Path plan;
  plan.header.frame_id = start.header.frame_id;
  plan.header.stamp = start.header.stamp;
  plan.poses.reserve(dense.size());
  for (std::size_t i = 0; i < dense.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = plan.header;
    pose.pose.position = dense[i];
    pose.pose.position.z = 0.0;
    const double direction = i + 1 < dense.size() ?
      yaw(dense[i], dense[i + 1]) :
      yaw(dense[i - 1], dense[i]);
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, direction);
    pose.pose.orientation = tf2::toMsg(orientation);
    plan.poses.push_back(pose);
  }
  if (plan.poses.size() >= 2) {
    plan.poses.back().pose.position.x = goal_point.x;
    plan.poses.back().pose.position.y = goal_point.y;
    if (valid_quaternion(goal.pose.orientation)) {
      plan.poses.back().pose.orientation = goal.pose.orientation;
    }
  }
  check_cancel();
  RCLCPP_INFO(
    logger_, "returned a %zu-pose guide-constrained global plan",
    plan.poses.size());
  return plan;
}

}  // namespace draw_path

PLUGINLIB_EXPORT_CLASS(
  draw_path::GuidedGlobalPlanner, nav2_core::GlobalPlanner)
