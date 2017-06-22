#pragma once

#include <opencv2/opencv.hpp>

#include <srrg_image_utils/depth_utils.h>
#include <srrg_types/defs.h>
#include <srrg_image_utils/depth_utils.h>

namespace srrg_projective_icp {

srrg_core::RawDepthImage applyBilateralFilter(
    const srrg_core::RawDepthImage& original_depth,
    int filter_size,
    float sigma) {
  cv::Mat float_image;
  srrg_core::convert_16UC1_to_32FC1(float_image, original_depth);

  cv::Mat smoothed_float = cv::Mat::zeros(float_image.size(), CV_32F);
  cv::bilateralFilter(float_image, smoothed_float, filter_size, sigma, sigma);

  cv::Mat smoothed_raw;
  srrg_core::convert_32FC1_to_16UC1(smoothed_raw, smoothed_float);
  return smoothed_raw;
}

}  // namespace srrg_projective_icp
