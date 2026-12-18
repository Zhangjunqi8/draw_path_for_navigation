#ifndef DRAW_PATH__GUIDE_STORE_HPP_
#define DRAW_PATH__GUIDE_STORE_HPP_

#include <filesystem>
#include <map>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"

namespace draw_path
{

struct Guide
{
  std::string frame_id;
  std::vector<geometry_msgs::msg::Point> points;
};

class GuideStore
{
public:
  explicit GuideStore(std::filesystem::path yaml_path);

  bool load_file(std::string & error);
  bool save_file(std::string & error) const;

  bool has(const std::string & id) const;
  const Guide & at(const std::string & id) const;
  void put(const std::string & id, Guide guide);
  std::vector<std::string> ids() const;

  static bool valid_id(const std::string & id);

private:
  std::filesystem::path yaml_path_;
  std::map<std::string, Guide> guides_;
};

}  // namespace draw_path

#endif  // DRAW_PATH__GUIDE_STORE_HPP_
