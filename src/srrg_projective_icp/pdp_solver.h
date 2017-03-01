#pragma once

#include <srrg_core_map/cloud.h>

#include "p3p_camera.h"
#include "pdp_defs.h"
#include "pdp_projector.h"

namespace srrg_projective_icp {

class PDPSolver {
  using Cloud = srrg_core_map::Cloud;

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  //! ctor
  PDPSolver() {}

  void init(const FloatImage& ref_depth, const Float3Image& ref_cv_normals,
            const FloatImage& ref_gray_image);

  void updateCurrent(const PDPProjector& projector, const Cloud& current,
                     const Eigen::Isometry3f& world_to_camera_pose);

  void init(const Camera& camera, const Vector4fVector& world_points,
            const Vector3fVector& world_points_normals,
            const Vector4fVector& image_points, const FloatImage& depth_image,
            const FloatImage& color_image,
            const Float3Image& reference_depth_image_normals);

  inline float kernelThreshold() const { return _kernel_thereshold; }

  inline void setKernelThreshold(float kernel_threshold) {
    _kernel_thereshold = kernel_threshold;
  }

  //! accessor to the camera
  const Camera& camera() const { return _camera; }

  //! chi square of the "good" points
  const float chiInliers() const { return _chi_inliers; }

  //! chi square of the "bad" points
  const float chiOutliers() const { return _chi_outliers; }

  //! number of inliers (an inlier is a point whose error is below kernel
  //! threshold)
  const int numInliers() const { return _num_inliers; }

  Eigen::Isometry3f oneRound(bool keep_outliers);

 protected:
  bool errorAndJacobian(Vector5f& error, Matrix5_6f& jacobian,
                        const Eigen::Vector4f& world_point,
                        const Eigen::Vector3f& world_point_normal);

  bool errorAndJacobian(Vector5f& error, Matrix5_6f& jacobian, int u, int v);

  void linearize(bool keep_outliers);

  void computeRefSobels();

  void computeSobels();

  bool _sobels_computed = false;
  float _kernel_thereshold = 1000.0f;  //< threshold for the kernel
  float _damping = 0.0f;               //< damping, to slow the solution

  int _num_inliers = 0;
  int _min_num_inliers = 0;

  Camera _camera;  //< this will hold our state
  const Vector4fVector* _world_points = nullptr;
  const Vector3fVector* _world_points_normals = nullptr;
  const Vector4fVector* _reference_image_points = nullptr;
  const FloatImage* _reference_depth_image = nullptr;
  const FloatImage* _reference_color_image = nullptr;
  const Float3Image* _reference_depth_image_normals = nullptr;

  FloatImage _ref_depth;
  FloatImage _ref_gray_image;
  Float3Image _ref_cv_normals;

  FloatImage _curr_depth;
  IntImage _curr_indices;
  const Cloud* _curr_cloud = nullptr;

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
