#pragma once
#include <memory>
#include <srrg_core_map/cloud.h>
#include <srrg_core_map/pinhole_camera_info.h>
#include <srrg_nicp/pinhole_projector.h>

namespace srrg_projective_icp {

/**
   This class encapsulates algorithm and parameters to project a 3D model onto
   an image,
   through a pinhole model.
 */
class PDPProjector : public srrg_nicp::PinholeProjector {
  using PinholeCameraInfo = srrg_core_map::PinholeCameraInfo;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Ptr = std::shared_ptr<PDPProjector>;
  using ConstPtr = std::shared_ptr<const PDPProjector>;

  //! ctor, initializes the inner fields
  PDPProjector(std::shared_ptr<PinholeCameraInfo> camera_info_ptr = nullptr,
               int rows = 0,
               int cols = 0)
      : srrg_nicp::PinholeProjector{}, _camera_info_ptr{camera_info_ptr} {
    this->setCameraInfo(_camera_info_ptr.get());
    if (rows > 0 && cols > 0) { this->setImageSize(rows, cols); }
  }

  static PDPProjector::Ptr makeProjector() {
    Eigen::Matrix3f camera_matrix;
    // TUM use 640 x 480 images.
    // clang-format off
    camera_matrix <<
      525.0, 0, 319.5,
      0, 525.0, 239.5,
      0, 0, 1;
    // clang-format on

    int cols = 640;
    int rows = 480;

    auto camera_info_ptr = std::shared_ptr<PinholeCameraInfo>(
        new PinholeCameraInfo("camera", "camera_frame", camera_matrix));
    auto projector_ptr =
        PDPProjector::Ptr(new PDPProjector(camera_info_ptr, rows, cols));
    return projector_ptr;
  }

  inline const srrg_core::Float3Image& points() const { return _points; }
  inline const srrg_core::Float3Image& rgb() const { return _rgb; }
  inline const srrg_core::Float3Image& normals() const { return _normals; }
  inline const srrg_core::Float3Image& smoothed_normals() const {
    return _smoothed_normals;
  }

 private:
  std::shared_ptr<PinholeCameraInfo> _camera_info_ptr = nullptr;
};

}  // srrg_projective_icp
