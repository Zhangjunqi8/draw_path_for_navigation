#include "draw_path/path_geometry.hpp"

#include <cmath>
#include <sstream>

namespace draw_path
{
namespace
{

double planar_distance(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool finite(const geometry_msgs::msg::Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) &&
         std::isfinite(point.z);
}

}  // namespace

double polyline_length(const std::vector<geometry_msgs::msg::Point> & points)
{
  double length = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    length += planar_distance(points[i - 1], points[i]);
  }
  return length;
}

GeometryResult normalize_stroke(
  const std::vector<geometry_msgs::msg::Point> & input,
  const PathLimits & limits)
{
  GeometryResult result;
  if (input.size() < 2) {
    result.message = "a path needs at least two points";
    return result;
  }
  if (input.size() > limits.maximum_points) {
    result.message = "the stroke has too many points";
    return result;
  }
  if (!(limits.minimum_sample_spacing > 0.0)) {
    result.message = "minimum_sample_spacing must be positive";
    return result;
  }

  std::vector<geometry_msgs::msg::Point> clean;
  clean.reserve(input.size());
  for (const auto & point : input) {
    if (!finite(point)) {
      result.message = "the stroke contains a non-finite coordinate";
      return result;
    }
    geometry_msgs::msg::Point p;
    p.x = point.x;
    p.y = point.y;
    p.z = 0.0;
    if (clean.empty() ||
      planar_distance(clean.back(), p) >= limits.minimum_sample_spacing)
    {
      clean.push_back(p);
    }
  }

  if (!input.empty()) {
    geometry_msgs::msg::Point last;
    last.x = input.back().x;
    last.y = input.back().y;
    last.z = 0.0;
    if (clean.empty()) {
      clean.push_back(last);
    } else if (planar_distance(clean.back(), last) > 1e-6) {
      if (planar_distance(clean.back(), last) <
        limits.minimum_sample_spacing && clean.size() >= 2)
      {
        clean.back() = last;
      } else {
        clean.push_back(last);
      }
    }
  }

  if (clean.size() < 2 || polyline_length(clean) < limits.minimum_length) {
    result.message = "the stroke is shorter than minimum_length";
    return result;
  }
  if (polyline_length(clean) > limits.maximum_length) {
    result.message = "the stroke is longer than maximum_length";
    return result;
  }

  result.success = true;
  result.points = std::move(clean);
  result.length = polyline_length(result.points);
  std::ostringstream message;
  message << "accepted " << result.points.size() << " points, " <<
    result.length << " m";
  result.message = message.str();
  return result;
}

}  // namespace draw_path
