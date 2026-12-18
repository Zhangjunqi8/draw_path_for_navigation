#include "draw_path/rviz/hand_drawn_path_tool.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <OgreVector.h>
#include <QEvent>
#include <pluginlib/class_list_macros.hpp>

#include "draw_path/path_geometry.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/render_panel.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction.hpp"
#include "rviz_common/viewport_mouse_event.hpp"
#include "rviz_rendering/render_window.hpp"

namespace draw_path
{
namespace
{

constexpr double kSampleSpacing = 0.05;
constexpr const char * kMapFrame = "map";
constexpr const char * kStageService = "/draw_path/stage_stroke";
constexpr const char * kLiveMarkerTopic = "/draw_path/live_marker";

double distance(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

HandDrawnPathTool::HandDrawnPathTool()
: projection_finder_(
    std::make_shared<rviz_rendering::ViewportProjectionFinder>())
{
}

HandDrawnPathTool::~HandDrawnPathTool() = default;

void HandDrawnPathTool::onInitialize()
{
  const auto abstraction = context_->getRosNodeAbstraction().lock();
  if (!abstraction) {
    return;
  }
  node_ = abstraction->get_raw_node();
  stage_client_ = node_->create_client<srv::StageStroke>(kStageService);
  live_marker_publisher_ =
    node_->create_publisher<visualization_msgs::msg::Marker>(
    kLiveMarkerTopic, rclcpp::QoS(5));
}

bool HandDrawnPathTool::mapIsFixedFrame() const
{
  return context_ && context_->getFixedFrame() == kMapFrame;
}

void HandDrawnPathTool::activate()
{
  drawing_ = false;
  points_.clear();
  if (!node_ || !stage_client_) {
    setStatus("ROS node is not available");
  } else if (!mapIsFixedFrame()) {
    setStatus("Set RViz Fixed Frame to 'map' before drawing");
  } else if (!stage_client_->service_is_ready()) {
    setStatus("Waiting for /draw_path/stage_stroke");
  } else {
    setStatus("Hold the left mouse button and drag to draw; release to stage");
  }
}

void HandDrawnPathTool::deactivate()
{
  if (drawing_) {
    cancel();
  }
}

int HandDrawnPathTool::processMouseEvent(
  rviz_common::ViewportMouseEvent & event)
{
  if (!node_ || !stage_client_ || !mapIsFixedFrame()) {
    return 0;
  }
  const auto projected =
    projection_finder_->getViewportPointProjectionOnXYPlane(
    event.panel->getRenderWindow(), event.x, event.y);

  if (event.leftDown()) {
    if (!projected.first) {
      setStatus("The mouse ray does not intersect the map plane");
      return 0;
    }
    geometry_msgs::msg::Point point;
    point.x = projected.second.x;
    point.y = projected.second.y;
    point.z = 0.0;
    begin(point);
    return Render;
  }

  if (drawing_ && event.type == QEvent::MouseMove && event.left()) {
    if (projected.first) {
      geometry_msgs::msg::Point point;
      point.x = projected.second.x;
      point.y = projected.second.y;
      point.z = 0.0;
      append(point, false);
    }
    return Render;
  }

  if (event.leftUp() && drawing_) {
    if (projected.first) {
      geometry_msgs::msg::Point point;
      point.x = projected.second.x;
      point.y = projected.second.y;
      point.z = 0.0;
      append(point, true);
    }
    finish();
    return Finished | Render;
  }
  return 0;
}

void HandDrawnPathTool::begin(const geometry_msgs::msg::Point & point)
{
  drawing_ = true;
  points_.clear();
  points_.push_back(point);
  publish_live_marker(true);
  setStatus("Drawing; release the left button to stage the stroke");
}

void HandDrawnPathTool::append(
  const geometry_msgs::msg::Point & point, bool force)
{
  if (points_.empty()) {
    return;
  }
  if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
    return;
  }
  const double step = distance(points_.back(), point);
  if (step > 2.0) {
    setStatus("Ignored a mouse projection jump larger than 2 m");
    return;
  }
  if (force || step >= kSampleSpacing) {
    if (step > 1e-6) {
      points_.push_back(point);
      publish_live_marker(force);
    }
  }
}

void HandDrawnPathTool::finish()
{
  drawing_ = false;
  PathLimits limits;
  limits.minimum_sample_spacing = 0.02;
  const GeometryResult candidate = normalize_stroke(points_, limits);
  if (!candidate.success) {
    setStatus(QString("Stroke rejected: ") +
      QString::fromStdString(candidate.message));
    publish_delete_marker();
    points_.clear();
    return;
  }
  if (!stage_client_->service_is_ready()) {
    setStatus("Cannot stage stroke: /draw_path/stage_stroke is unavailable");
    publish_delete_marker();
    points_.clear();
    return;
  }

  auto request = std::make_shared<srv::StageStroke::Request>();
  request->frame_id = kMapFrame;
  request->points = candidate.points;
  (void)stage_client_->async_send_request(request);
  // The manager's persistent draft marker replaces this temporary preview.
  publish_delete_marker();
  setStatus("Stroke sent to draw_path manager; save it from the panel");
  points_.clear();
}

void HandDrawnPathTool::cancel()
{
  drawing_ = false;
  points_.clear();
  publish_delete_marker();
}

void HandDrawnPathTool::publish_live_marker(bool force)
{
  if (!live_marker_publisher_ || points_.empty()) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (!force && now - last_marker_time_ < std::chrono::milliseconds(50)) {
    return;
  }

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = kMapFrame;
  marker.header.stamp = node_->now();
  marker.ns = "draw_path_live";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.04;
  marker.color.r = 1.0f;
  marker.color.g = 0.65f;
  marker.color.b = 0.0f;
  marker.color.a = 1.0f;
  marker.points = points_;
  for (auto & point : marker.points) {
    point.z = 0.03;
  }
  live_marker_publisher_->publish(marker);
  last_marker_time_ = now;
}

void HandDrawnPathTool::publish_delete_marker()
{
  if (!live_marker_publisher_) {
    return;
  }
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = kMapFrame;
  marker.header.stamp = node_->now();
  marker.ns = "draw_path_live";
  marker.id = 0;
  marker.action = visualization_msgs::msg::Marker::DELETE;
  live_marker_publisher_->publish(marker);
}

}  // namespace draw_path

PLUGINLIB_EXPORT_CLASS(draw_path::HandDrawnPathTool, rviz_common::Tool)
