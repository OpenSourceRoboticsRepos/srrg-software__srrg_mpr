#pragma once

#include <map>
#include <string>

namespace srrg_projective_icp {

class Config {
 public:
  enum class Camera { NONE, Xtion320x240, Xtion640x480, Kinect640x480, Kinect160x120, ICL640x480};

  static Camera FromString(const std::string& str_config);

 private:
  static const std::map<std::string, Camera> str_to_config_map;
};

}  // namespace srrg_projective_icp
