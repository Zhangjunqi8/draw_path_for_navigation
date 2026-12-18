#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "draw_path/guide_store.hpp"
#include "draw_path/path_geometry.hpp"
#include "draw_path/srv/activate_guide.hpp"
#include "draw_path/srv/clear_draft.hpp"
#include "draw_path/srv/list_guides.hpp"
#include "draw_path/srv/load_guide.hpp"
#include "draw_path/srv/save_guide.hpp"
#include "draw_path/srv/stage_stroke.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace draw_path
{
namespace
{

std::filesystem::path expand_home(const std::string & input)
{
  if (!input.empty() && input[0] == '~') {
    const char * home = std::getenv("HOME");
    if (home != nullptr) {
      return std::filesystem::path(home) / input.substr(
        input.size() > 1 && input[1] == '/' ? 2 : 1);
    }
  }
  return std::filesystem::path(input);
}

visualization_msgs::msg::Marker line_marker(
  const std::string & frame,
  const std::vector<geometry_msgs::msg::Point> & points,
  float red, float green, float blue, double width,
  const rclcpp::Time & stamp)
{
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = frame;
  marker.header.stamp = stamp;
  marker.ns = "draw_path";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = points.empty() ?
    visualization_msgs::msg::Marker::DELETE :
    visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = width;
  marker.color.r = red;
  marker.color.g = green;
  marker.color.b = blue;
  marker.color.a = 1.0f;
  marker.points = points;
  for (auto & point : marker.points) {
    point.z = 0.03;
  }
  return marker;
}

}  // namespace

class GuideManager : public rclcpp::Node
{
public:
  GuideManager()
  : rclcpp::Node("draw_path_manager")
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    const std::string storage_path = declare_parameter<std::string>(
      "storage_path", "~/.ros/draw_path/guides.yaml");
    limits_.minimum_sample_spacing = declare_parameter<double>(
      "minimum_sample_spacing", 0.05);
    limits_.minimum_length = declare_parameter<double>("minimum_length", 0.20);
    limits_.maximum_length = declare_parameter<double>(
      "maximum_length", 1000.0);
    limits_.maximum_points = static_cast<std::size_t>(
      declare_parameter<int>("maximum_points", 10000));

    store_ = std::make_unique<GuideStore>(expand_home(storage_path));
    std::string error;
    if (!store_->load_file(error)) {
      RCLCPP_FATAL(get_logger(), "%s", error.c_str());
      throw std::runtime_error(error);
    }

    const auto transient_marker_qos =
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    draft_marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>(
      "/draw_path/draft_marker", transient_marker_qos);
    active_marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>(
      "/draw_path/active_marker", transient_marker_qos);
    active_route_publisher_ = create_publisher<nav_msgs::msg::Path>(
      "/draw_path/active_route", rclcpp::QoS(rclcpp::KeepLast(1))
      .reliable().transient_local());

    stage_service_ = create_service<srv::StageStroke>(
      "/draw_path/stage_stroke",
      std::bind(
        &GuideManager::stage_stroke, this, std::placeholders::_1,
        std::placeholders::_2));
    save_service_ = create_service<srv::SaveGuide>(
      "/draw_path/save_guide",
      std::bind(
        &GuideManager::save_guide, this, std::placeholders::_1,
        std::placeholders::_2));
    load_service_ = create_service<srv::LoadGuide>(
      "/draw_path/load_guide",
      std::bind(
        &GuideManager::load_guide, this, std::placeholders::_1,
        std::placeholders::_2));
    activate_service_ = create_service<srv::ActivateGuide>(
      "/draw_path/activate_guide",
      std::bind(
        &GuideManager::activate_guide, this, std::placeholders::_1,
        std::placeholders::_2));
    list_service_ = create_service<srv::ListGuides>(
      "/draw_path/list_guides",
      std::bind(
        &GuideManager::list_guides, this, std::placeholders::_1,
        std::placeholders::_2));
    clear_service_ = create_service<srv::ClearDraft>(
      "/draw_path/clear_draft",
      std::bind(
        &GuideManager::clear_draft, this, std::placeholders::_1,
        std::placeholders::_2));

    RCLCPP_INFO(
      get_logger(), "guide manager ready; loaded %zu saved guides",
      store_->ids().size());
  }

private:
  void stage_stroke(
    const std::shared_ptr<srv::StageStroke::Request> request,
    std::shared_ptr<srv::StageStroke::Response> response)
  {
    if (request->frame_id != map_frame_) {
      response->message = "stroke frame '" + request->frame_id +
        "' does not match configured map frame '" + map_frame_ + "'";
      return;
    }
    const GeometryResult normalized =
      normalize_stroke(request->points, limits_);
    if (!normalized.success) {
      response->message = normalized.message;
      return;
    }
    draft_ = Guide{map_frame_, normalized.points};
    publish_marker(
      draft_marker_publisher_, draft_->frame_id, draft_->points,
      0.10f, 0.75f, 1.0f, 0.05);
    response->success = true;
    response->point_count = static_cast<uint32_t>(draft_->points.size());
    response->message = normalized.message;
  }

  void save_guide(
    const std::shared_ptr<srv::SaveGuide::Request> request,
    std::shared_ptr<srv::SaveGuide::Response> response)
  {
    if (!draft_) {
      response->message = "there is no staged stroke to save";
      return;
    }
    if (!GuideStore::valid_id(request->id)) {
      response->message =
        "id must contain only letters, digits, underscore, or hyphen (1-64 characters)";
      return;
    }
    if (store_->has(request->id) && !request->overwrite) {
      response->message = "guide already exists; set overwrite to replace it";
      return;
    }
    store_->put(request->id, *draft_);
    std::string error;
    if (!store_->save_file(error)) {
      response->message = error;
      return;
    }
    response->success = true;
    response->message = "saved guide '" + request->id + "'";
  }

  void load_guide(
    const std::shared_ptr<srv::LoadGuide::Request> request,
    std::shared_ptr<srv::LoadGuide::Response> response)
  {
    std::string error;
    if (!store_->load_file(error)) {
      response->message = error;
      return;
    }
    if (!store_->has(request->id)) {
      response->message = "unknown guide '" + request->id + "'";
      return;
    }
    const Guide & guide = store_->at(request->id);
    if (guide.frame_id != map_frame_) {
      response->message = "saved frame '" + guide.frame_id +
        "' does not match configured map frame '" + map_frame_ + "'";
      return;
    }
    draft_ = guide;
    publish_marker(
      draft_marker_publisher_, draft_->frame_id, draft_->points,
      0.10f, 0.75f, 1.0f, 0.05);
    response->success = true;
    response->point_count = static_cast<uint32_t>(draft_->points.size());
    response->message = "loaded guide '" + request->id + "' as draft";
  }

  void activate_guide(
    const std::shared_ptr<srv::ActivateGuide::Request> request,
    std::shared_ptr<srv::ActivateGuide::Response> response)
  {
    std::string error;
    if (!store_->load_file(error)) {
      response->message = error;
      return;
    }
    if (!store_->has(request->id)) {
      response->message = "unknown guide '" + request->id + "'";
      return;
    }
    const Guide & guide = store_->at(request->id);
    if (guide.frame_id != map_frame_) {
      response->message = "saved frame '" + guide.frame_id +
        "' does not match configured map frame '" + map_frame_ + "'";
      return;
    }
    const GeometryResult normalized =
      normalize_stroke(guide.points, limits_);
    if (!normalized.success) {
      response->message = "saved guide is invalid: " + normalized.message;
      return;
    }
    active_ = Guide{guide.frame_id, normalized.points};
    active_id_ = request->id;
    publish_active();
    response->success = true;
    response->point_count =
      static_cast<uint32_t>(active_->points.size());
    response->message = "activated guide '" + request->id + "'";
  }

  void list_guides(
    const std::shared_ptr<srv::ListGuides::Request>,
    std::shared_ptr<srv::ListGuides::Response> response)
  {
    response->ids = store_->ids();
    response->message = "listed " + std::to_string(response->ids.size()) +
      " guides";
  }

  void clear_draft(
    const std::shared_ptr<srv::ClearDraft::Request>,
    std::shared_ptr<srv::ClearDraft::Response> response)
  {
    draft_.reset();
    publish_marker(
      draft_marker_publisher_, map_frame_, {}, 0.0f, 0.0f, 0.0f, 0.01);
    response->success = true;
    response->message = "draft cleared";
  }

  void publish_active()
  {
    publish_marker(
      active_marker_publisher_, active_->frame_id, active_->points,
      0.10f, 1.0f, 0.25f, 0.04);

    nav_msgs::msg::Path path;
    path.header.frame_id = active_->frame_id;
    path.header.stamp = now();
    path.poses.reserve(active_->points.size());
    for (const auto & point : active_->points) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position = point;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }
    active_route_publisher_->publish(path);
    RCLCPP_INFO(
      get_logger(), "active route '%s': %zu points",
      active_id_.c_str(), path.poses.size());
  }

  void publish_marker(
    const rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr &
    publisher,
    const std::string & frame,
    const std::vector<geometry_msgs::msg::Point> & points,
    float red, float green, float blue, double width)
  {
    publisher->publish(
      line_marker(frame, points, red, green, blue, width, now()));
  }

  std::string map_frame_;
  PathLimits limits_;
  std::unique_ptr<GuideStore> store_;
  std::optional<Guide> draft_;
  std::optional<Guide> active_;
  std::string active_id_;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
    draft_marker_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
    active_marker_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr active_route_publisher_;
  rclcpp::Service<srv::StageStroke>::SharedPtr stage_service_;
  rclcpp::Service<srv::SaveGuide>::SharedPtr save_service_;
  rclcpp::Service<srv::LoadGuide>::SharedPtr load_service_;
  rclcpp::Service<srv::ActivateGuide>::SharedPtr activate_service_;
  rclcpp::Service<srv::ListGuides>::SharedPtr list_service_;
  rclcpp::Service<srv::ClearDraft>::SharedPtr clear_service_;
};

}  // namespace draw_path

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<draw_path::GuideManager>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
