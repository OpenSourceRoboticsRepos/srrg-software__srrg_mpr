#pragma once
#include "srrg_types/defs.h"
#include "srrg_types/cloud_3d.h"

namespace srrg_projective_icp {
  using namespace srrg_core;
  
  Float3Image replicateChannels(const FloatImage& src);

  void tileImages(cv::Mat& dest, const std::vector<cv::Mat> src_images, bool horizontal);

  
}
