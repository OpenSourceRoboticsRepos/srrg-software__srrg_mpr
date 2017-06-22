#pragma once
#include <iostream>
#include <srrg_nicp/pinhole_projector.h>
#include <srrg_types/pinhole_camera_info.h>
#include <vector>

#include "pyramid_calculator.h"

namespace srrg_projective_icp {

using CloudsVector = std::vector<srrg_core::Cloud3D>;
using srrg_nicp::PinholeProjector;
using srrg_core::IntImage;
using srrg_core::PinholeCameraInfo;

class CloudSparsifier {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

 public:
  using Cloud = srrg_core::Cloud3D;
  CloudSparsifier();
  ~CloudSparsifier() {}

  // set
  inline void setLevelParametersVector(const LevelParametersVector& lvp) {
    _level_parameters_vector = lvp;
  }
  inline void setCloud(const Cloud& cloud_) { _cloud = cloud_; }
  inline void setCameraMatrix(const Eigen::Matrix3f& camera_matrix_) {
    _camera_matrix = camera_matrix_;
  }
  inline void setRowsCols(const int rows, const int cols) {
    _rows = rows;
    _cols = cols;
  }

  // get
  inline CloudsVector& cloudsVector() { return _clouds_vector; }

  // do stuff
  void prepareContainers();
  void compute();

 protected:
  void shrinkOnIndices(Cloud& cloud, IntImage& indices);

 private:
  Cloud _cloud;
  LevelParametersVector _level_parameters_vector;
  CloudsVector _clouds_vector;
  bool _preparation_done;
  Eigen::Matrix3f _camera_matrix;
  int _rows;
  int _cols;

  PinholeProjector* _projector;
  PinholeCameraInfo* _camera_info;
};

}  // namespace srrg_projective_icp
