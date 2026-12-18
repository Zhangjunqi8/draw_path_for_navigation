#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>

#include "draw_path/guide_store.hpp"

TEST(GuideStore, RoundTripsAFile)
{
  const auto unique = std::to_string(
    std::chrono::steady_clock::now().time_since_epoch().count());
  const auto directory =
    std::filesystem::temp_directory_path() / ("draw_path_" + unique);
  const auto file = directory / "guides.yaml";

  draw_path::Guide guide;
  guide.frame_id = "map";
  for (double x : {0.0, 0.2, 0.4}) {
    geometry_msgs::msg::Point point;
    point.x = x;
    guide.points.push_back(point);
  }

  draw_path::GuideStore writer(file);
  writer.put("route-01", guide);
  std::string error;
  ASSERT_TRUE(writer.save_file(error)) << error;

  draw_path::GuideStore reader(file);
  ASSERT_TRUE(reader.load_file(error)) << error;
  ASSERT_TRUE(reader.has("route-01"));
  EXPECT_EQ(reader.at("route-01").frame_id, "map");
  EXPECT_EQ(reader.at("route-01").points.size(), 3u);
  EXPECT_DOUBLE_EQ(reader.at("route-01").points.back().x, 0.4);

  std::filesystem::remove_all(directory);
}

TEST(GuideStore, ValidatesIdentifiers)
{
  EXPECT_TRUE(draw_path::GuideStore::valid_id("route_01-west"));
  EXPECT_FALSE(draw_path::GuideStore::valid_id(""));
  EXPECT_FALSE(draw_path::GuideStore::valid_id("../bad"));
  EXPECT_FALSE(draw_path::GuideStore::valid_id("has space"));
}
