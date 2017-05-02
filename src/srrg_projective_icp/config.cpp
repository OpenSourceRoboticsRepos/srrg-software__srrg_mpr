#include "srrg_projective_icp/config.h"

namespace srrg_projective_icp {

const std::map<std::string, Config::Camera> Config::str_to_config_map = {
    {"Xtion320x240", Config::Camera::Xtion320x240},
    {"Xtion640x480", Config::Camera::Xtion640x480},
    {"Kinect640x480", Config::Camera::Kinect640x480},
    {"Kinect160x120", Config::Camera::Kinect160x120},
    {"ICL640x480", Config::Camera::ICL640x480},
};

Config::Camera Config::FromString(const std::string& str_config) {
  auto config_iter = Config::str_to_config_map.find(str_config);
  if (config_iter == Config::str_to_config_map.end()) {
    std::string msg = "No config found for '" + str_config + "'";
    throw std::runtime_error(msg);
  }
  return config_iter->second;
}

}  // namespace srrg_projective_icp
