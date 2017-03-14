#pragma once

#include <srrg_core_map/cloud.h>
#include <srrg_nicp/base_solver.h>

#include "p3p_camera.h"
#include "pdp_defs.h"
#include "pdp_projector.h"

namespace srrg_projective_icp {

// TODO(igor&bartolo): still need to make sure pdp solver follows the base
// solver interface.

class PDPSolver : public srrg_nicp::BaseSolver {
  using Cloud = srrg_core_map::Cloud;

  enum class Target { REF, CURR };

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  //! ctor
  PDPSolver() {}

  void updateRef(const PDPProjector& projector, const Cloud& cloud);

  void updateCurrent(const PDPProjector& projector, const Cloud& current,
                     const Eigen::Isometry3f& world_to_camera_pose);

  inline float kernelThreshold() const { return _kernel_thereshold; }

  inline void setKernelThreshold(float kernel_threshold) {
    _kernel_thereshold = kernel_threshold;
  }

  //! chi square of the "good" points
  const float chiInliers() const { return _chi_inliers; }

  //! chi square of the "bad" points
  const float chiOutliers() const { return _chi_outliers; }

  //! number of inliers (an inlier is a point whose error is below kernel
  //! threshold)
  const int numInliers() const { return _num_inliers; }

  Eigen::Isometry3f oneRound(bool keep_outliers);

  inline FloatImage& ref_depth() { return _ref_depth; }
  inline FloatImage& curr_depth() { return _curr_depth; }

  inline IntImage& ref_indices() { return _ref_indices; }
  inline IntImage& curr_indices() { return _curr_indices; }

 protected:
  bool errorAndJacobian(Vector5f& error, Matrix5_6f& jacobian, int u, int v);

  void linearize(bool keep_outliers);

  void computeRefSobels();

  void computeCvImages(Target target, const IntImage& indices,
                       const Cloud& cloud);

  bool _sobels_computed = false;
  float _kernel_thereshold = 1000.0f;  //< threshold for the kernel
  float _damping = 0.0f;               //< damping, to slow the solution

  int _num_inliers = 0;
  int _min_num_inliers = 0;

  FloatImage _ref_depth;
  FloatImage _ref_gray_image;
  Float3Image _ref_cv_normals;
  IntImage _ref_indices;

  FloatImage _curr_depth;
  FloatImage _curr_gray_image;
  Float3Image _curr_cv_normals;
  IntImage _curr_indices;

  const Cloud* _curr_cloud = nullptr;
  const Cloud* _ref_cloud = nullptr;

  FloatImage _color_sobel_v;
  FloatImage _color_sobel_u;

  FloatImage _d_sobel_v;
  FloatImage _d_sobel_u;

  Float3Image _normal_sobel_u;
  Float3Image _normal_sobel_v;

  Matrix6f _H;
  Vector6f _b;

  Eigen::Isometry3f _world_to_camera_pose = Eigen::Isometry3f::Identity();

  float _chi_inliers = 0.0f;
  float _chi_outliers = 0.0f;

  Eigen::Matrix3f _camera_matrix = Eigen::Matrix3f::Zero();
};
}
