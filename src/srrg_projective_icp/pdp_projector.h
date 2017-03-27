#pragma once
#include <memory>
#include <srrg_core_map/cloud.h>
#include <srrg_core_map/pinhole_camera_info.h>
#include <srrg_nicp/pinhole_projector.h>

#include "srrg_projective_icp/config.h"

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
  using UniquePtr = std::unique_ptr<PDPProjector>;

  //! ctor, initializes the inner fields
  PDPProjector(std::shared_ptr<PinholeCameraInfo> camera_info_ptr = nullptr,
               int rows = 0,
               int cols = 0);

  static PDPProjector::UniquePtr makeProjector(Config::Camera config);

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
