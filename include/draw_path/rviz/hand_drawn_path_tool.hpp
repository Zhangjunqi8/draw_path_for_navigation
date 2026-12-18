#ifndef DRAW_PATH__RVIZ__HAND_DRAWN_PATH_TOOL_HPP_
#define DRAW_PATH__RVIZ__HAND_DRAWN_PATH_TOOL_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "draw_path/srv/stage_stroke.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/tool.hpp"
#include "rviz_rendering/viewport_projection_finder.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace rviz_common
{
class ViewportMouseEvent;
}

namespace draw_path
{

class HandDrawnPathTool : public rviz_common::Tool
{
public:
  HandDrawnPathTool();
  ~HandDrawnPathTool() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  int processMouseEvent(
    rviz_common::ViewportMouseEvent & event) override;

private:
  bool mapIsFixedFrame() const;
  void begin(const geometry_msgs::msg::Point & point);
  void append(const geometry_msgs::msg::Point & point, bool force);
  void finish();
  void cancel();
  void publish_live_marker(bool force);
  void publish_delete_marker();

  std::shared_ptr<rviz_rendering::ViewportProjectionFinder>
    projection_finder_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<srv::StageStroke>::SharedPtr stage_client_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
    live_marker_publisher_;

  std::vector<geometry_msgs::msg::Point> points_;
  bool drawing_{false};
  std::chrono::steady_clock::time_point last_marker_time_;
};

}  // namespace draw_path

#endif  // DRAW_PATH__RVIZ__HAND_DRAWN_PATH_TOOL_HPP_
