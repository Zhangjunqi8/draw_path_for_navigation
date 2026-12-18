#include "draw_path/guide_store.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <system_error>

#include <yaml-cpp/yaml.h>

namespace draw_path
{

GuideStore::GuideStore(std::filesystem::path yaml_path)
: yaml_path_(std::move(yaml_path))
{
}

bool GuideStore::valid_id(const std::string & id)
{
  if (id.empty() || id.size() > 64) {
    return false;
  }
  return std::all_of(id.begin(), id.end(), [](const unsigned char c) {
      return std::isalnum(c) || c == '_' || c == '-';
    });
}

bool GuideStore::load_file(std::string & error)
{
  guides_.clear();
  std::error_code ec;
  if (!std::filesystem::exists(yaml_path_, ec)) {
    if (ec) {
      error = "cannot inspect guide file: " + ec.message();
      return false;
    }
    return true;
  }

  try {
    YAML::Node root = YAML::LoadFile(yaml_path_.string());
    if (!root.IsMap() || !root["format_version"] ||
      root["format_version"].as<int>() != 1)
    {
      error = "unsupported or missing format_version in guide file";
      return false;
    }
    const YAML::Node guides = root["guides"];
    if (!guides || !guides.IsMap()) {
      error = "guide file is missing the guides map";
      return false;
    }

    std::map<std::string, Guide> parsed;
    for (const auto & entry : guides) {
      const std::string id = entry.first.as<std::string>();
      if (!valid_id(id)) {
        throw std::runtime_error("invalid guide id: " + id);
      }
      const YAML::Node item = entry.second;
      Guide guide;
      guide.frame_id = item["frame_id"].as<std::string>();
      if (guide.frame_id.empty()) {
        throw std::runtime_error("empty frame_id for guide: " + id);
      }
      const YAML::Node points = item["points"];
      if (!points || !points.IsSequence()) {
        throw std::runtime_error("points must be a sequence for guide: " + id);
      }
      for (const auto & node : points) {
        geometry_msgs::msg::Point point;
        point.x = node["x"].as<double>();
        point.y = node["y"].as<double>();
        point.z = node["z"] ? node["z"].as<double>() : 0.0;
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z))
        {
          throw std::runtime_error("non-finite point in guide: " + id);
        }
        point.z = 0.0;
        guide.points.push_back(point);
      }
      if (guide.points.size() < 2) {
        throw std::runtime_error("guide has fewer than two points: " + id);
      }
      parsed.emplace(id, std::move(guide));
    }
    guides_ = std::move(parsed);
  } catch (const std::exception & exception) {
    error = std::string("cannot parse guide file: ") + exception.what();
    return false;
  }
  return true;
}

bool GuideStore::save_file(std::string & error) const
{
  std::error_code ec;
  if (yaml_path_.has_parent_path()) {
    std::filesystem::create_directories(yaml_path_.parent_path(), ec);
    if (ec) {
      error = "cannot create guide directory: " + ec.message();
      return false;
    }
  }

  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "format_version" << YAML::Value << 1;
  out << YAML::Key << "guides" << YAML::Value << YAML::BeginMap;
  for (const auto & [id, guide] : guides_) {
    out << YAML::Key << id << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "frame_id" << YAML::Value << guide.frame_id;
    out << YAML::Key << "points" << YAML::Value << YAML::BeginSeq;
    for (const auto & point : guide.points) {
      out << YAML::Flow << YAML::BeginMap;
      out << YAML::Key << "x" << YAML::Value << point.x;
      out << YAML::Key << "y" << YAML::Value << point.y;
      out << YAML::Key << "z" << YAML::Value << 0.0;
      out << YAML::EndMap;
    }
    out << YAML::EndSeq << YAML::EndMap;
  }
  out << YAML::EndMap << YAML::EndMap;

  std::filesystem::path temporary = yaml_path_;
  temporary += ".tmp";
  {
    std::ofstream stream(temporary, std::ios::binary | std::ios::trunc);
    if (!stream) {
      error = "cannot open temporary guide file for writing";
      return false;
    }
    stream << out.c_str() << '\n';
    stream.flush();
    if (!stream) {
      error = "failed while writing temporary guide file";
      return false;
    }
  }

  std::filesystem::rename(temporary, yaml_path_, ec);
  if (ec) {
    // std::filesystem::rename does not replace an existing file on Windows.
    std::error_code remove_error;
    std::filesystem::remove(yaml_path_, remove_error);
    ec.clear();
    std::filesystem::rename(temporary, yaml_path_, ec);
  }
  if (ec) {
    std::filesystem::remove(temporary, ec);
    error = "cannot replace guide file";
    return false;
  }
  return true;
}

bool GuideStore::has(const std::string & id) const
{
  return guides_.find(id) != guides_.end();
}

const Guide & GuideStore::at(const std::string & id) const
{
  return guides_.at(id);
}

void GuideStore::put(const std::string & id, Guide guide)
{
  guides_[id] = std::move(guide);
}

std::vector<std::string> GuideStore::ids() const
{
  std::vector<std::string> result;
  result.reserve(guides_.size());
  for (const auto & entry : guides_) {
    result.push_back(entry.first);
  }
  return result;
}

}  // namespace draw_path
