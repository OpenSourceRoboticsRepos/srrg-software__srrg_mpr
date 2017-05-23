#include "srrg_projective_icp/pdp_projector.h"

namespace srrg_projective_icp {

PDPProjector::PDPProjector(std::shared_ptr<PinholeCameraInfo> camera_info_ptr,
                           int rows,
                           int cols)
    : srrg_nicp::PinholeProjector{}, _camera_info_ptr{camera_info_ptr} {
  this->setCameraInfo(_camera_info_ptr.get());
  if (rows > 0 && cols > 0) { this->setImageSize(rows, cols); }
}

PDPProjector::UniquePtr PDPProjector::makeProjector(Config::Camera config) {
  Eigen::Matrix3f camera_matrix;

  // initialize to bad values
  int cols = -1;
  int rows = -1;

  switch (config) {
    case Config::Camera::Xtion320x240: {
      // clang-format off
      camera_matrix <<
        285.171, 0, 160,
        0, 285.171, 120,
        0, 0, 1;
      // clang-format on
      cols = 320;
      rows = 240;
      break;
    }
    case Config::Camera::Xtion640x480: {
      // clang-format off
      camera_matrix <<
          525.0, 0, 319.5,
          0, 525.0, 239.5,
          0, 0, 1;
      // clang-format on
      cols = 640;
      rows = 480;
      break;
    }
    case Config::Camera::ICL640x480: {
      // clang-format off
      camera_matrix <<
          481.2, 0, 319.5,
          0, 481.0, 239.5,
          0, 0, 1;
      // clang-format on
      cols = 640;
      rows = 480;
      break;
    }
    case Config::Camera::Kinect640x480: {
      // clang-format off
      camera_matrix <<
          525.0, 0, 319.5,
          0, 525.0, 239.5,
          0, 0, 1;
      // clang-format on
      cols = 640;
      rows = 480;
      break;
    }
    case Config::Camera::Kinect160x120: {
      // clang-format off
      camera_matrix <<
          131.25, 0, 80,
          0, 131.25, 60,
          0, 0, 1;
      // clang-format on
      cols = 160;
      rows = 120;
      break;
    }
    case Config::Camera::NONE: {
      break;
    }
  }
  if (rows < 0 || cols < 0) {
    throw std::runtime_error("Wrong config provided to projector");
  }

  auto camera_info_ptr = std::shared_ptr<PinholeCameraInfo>(
      new PinholeCameraInfo("camera", "camera_frame", camera_matrix));

  return PDPProjector::UniquePtr(new PDPProjector(camera_info_ptr, rows, cols));
}

}  // srrg_projective_icp
