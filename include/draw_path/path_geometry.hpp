#ifndef DRAW_PATH__PATH_GEOMETRY_HPP_
#define DRAW_PATH__PATH_GEOMETRY_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"

namespace draw_path
{

struct PathLimits
{
  double minimum_sample_spacing{0.02};
  double minimum_length{0.20};
  double maximum_length{1000.0};
  std::size_t maximum_points{10000};
};

struct GeometryResult
{
  bool success{false};
  std::vector<geometry_msgs::msg::Point> points;
  std::string message;
  double length{0.0};
};

GeometryResult normalize_stroke(
  const std::vector<geometry_msgs::msg::Point> & input,
  const PathLimits & limits);

double polyline_length(const std::vector<geometry_msgs::msg::Point> & points);

}  // namespace draw_path

#endif  // DRAW_PATH__PATH_GEOMETRY_HPP_
