#include <gtest/gtest.h>

#include <cmath>

#include "draw_path/path_geometry.hpp"

namespace
{

geometry_msgs::msg::Point point(double x, double y)
{
  geometry_msgs::msg::Point result;
  result.x = x;
  result.y = y;
  return result;
}

}  // namespace

TEST(PathGeometry, RemovesCloseSamplesAndPreservesEndpoints)
{
  draw_path::PathLimits limits;
  limits.minimum_sample_spacing = 0.1;
  const std::vector<geometry_msgs::msg::Point> input{
    point(0.0, 0.0), point(0.01, 0.0), point(0.2, 0.0),
    point(0.4, 0.0), point(0.405, 0.0)};
  const auto result = draw_path::normalize_stroke(input, limits);
  ASSERT_TRUE(result.success);
  EXPECT_EQ(result.points.size(), 3u);
  EXPECT_NEAR(result.points.front().x, 0.0, 1e-12);
  EXPECT_NEAR(result.points.back().x, 0.405, 1e-12);
}

TEST(PathGeometry, RejectsShortAndNonFiniteStrokes)
{
  draw_path::PathLimits limits;
  auto result = draw_path::normalize_stroke(
    {point(0.0, 0.0), point(0.1, 0.0)}, limits);
  EXPECT_FALSE(result.success);

  result = draw_path::normalize_stroke(
    {point(0.0, 0.0), point(std::nan(""), 0.0)}, limits);
  EXPECT_FALSE(result.success);
}
