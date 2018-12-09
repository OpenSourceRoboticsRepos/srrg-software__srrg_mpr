#pragma once
#include "srrg_types/cloud_3d.h"
#include "srrg_types/defs.h"

namespace srrg_mpr {

  //! @brief replicates the content of src on a 3 channel image
  srrg_core::Float3Image replicateChannels(const srrg_core::FloatImage& src);

  //! @brief tiles the src_images in a single dest image
  void tileImages(cv::Mat& dest,
                  const std::vector<cv::Mat> src_images,
                  bool horizontal);

  //! @brief shrinks the depth image (kr and kc should be divider of rows and cols)
  void shrinkDepth(srrg_core::FloatImage& dest,
                   const srrg_core::FloatImage& src,
                   int kr,
                   int kc,
                   bool interpolate = true);

  //! @brief shrinks the intensity image (kr and kc should be divider of rows and cols)
  void shrinkIntensity(srrg_core::FloatImage& dest,
                       const srrg_core::FloatImage& src,
                       const srrg_core::FloatImage& src_depth,
                       int kr,
                       int kc);

  //! @brief utility to convert the spherical camera matrix (Vector4f) to a
  //! standard, pinhole-like, camera matrix (Matrix3f)
  void convertCameraMatrix(Eigen::Matrix3f& dest,
                           const Eigen::Vector4f& src,
                           const int rows,
                           const int cols);

}
