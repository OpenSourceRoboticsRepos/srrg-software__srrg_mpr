#pragma once

#include <srrg_core_map/cloud.h>
#include <srrg_nicp/base_solver.h>

#include "srrg_projective_icp/pdp_defs.h"
#include "srrg_projective_icp/pdp_projector.h"

namespace srrg_projective_icp {

class PDPSolver : public srrg_nicp::BaseSolver {
  using Cloud = srrg_core_map::Cloud;

  enum class Target { MOVING, STATIC };

  struct ThingsINeedFromMoving {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    bool is_good;
    float depth;
    float intensity;
    Eigen::Vector3f normal;
    Eigen::Vector3f point;
    inline void reset() {
      is_good = false;
      depth = 0;
      intensity = 0;
      normal.setZero();
      point.setZero();
    }
  };

  struct ThingsINeedFromFixed : public ThingsINeedFromMoving {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    float depth_derivative_u;
    float depth_derivative_v;
    float intensity_derivative_u;
    float intensity_derivative_v;
    Eigen::Vector3f normal_derivative_u;
    Eigen::Vector3f normal_derivative_v;
    inline void reset() {
      ThingsINeedFromMoving::reset();
      depth_derivative_u = 0;
      depth_derivative_v = 0;
      intensity_derivative_u = 0;
      intensity_derivative_v = 0;
      normal_derivative_u.setZero();
      normal_derivative_v.setZero();
    }
  };

  void packThingsINeedFromMoving(
      ThingsINeedFromMoving **things_image,
      const FloatImage &depth_image,
      const IntImage &indices_image,
      const Cloud &cloud,
      const Eigen::Isometry3f &transform = Eigen::Isometry3f::Identity());

  void packThingsINeedFromFixed(ThingsINeedFromFixed **things_image,
                                const FloatImage &depth_image,
                                const IntImage &indices_image,
                                const Cloud &cloud);

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  //! ctor
  explicit PDPSolver(const PDPProjector::ConstPtr projector,
                     bool show_images = false);

  void setMovingModel(const Cloud *cloud) override;
  void setStaticModel(const Cloud *cloud) override;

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

  void oneRound(bool keep_outliers = false) override;

  inline FloatImage &ref_depth() { return _moving_depth; }
  inline FloatImage &curr_depth() { return _static_depth; }

  inline IntImage &ref_indices() { return _moving_indices; }
  inline IntImage &curr_indices() { return _static_indices; }

 protected:
  using EigenNormalMat =
      Eigen::Matrix<Eigen::Vector3f, Eigen::Dynamic, Eigen::Dynamic>;

  void updateProjections(Target which_cloud);

  bool errorAndJacobian(Vector5f &error, Matrix5_6f &jacobian, int u, int v);
  bool errorAndJacobianThings(Vector5f &error, Matrix5_6f &jacobian, int u, int v);

  void linearize();

  void computeStaticSobels();

  void computeCvImages(Target target,
                       const IntImage &indices,
                       const Cloud &cloud);

  void showProjectionDifference() const;

  void showImages(Target target) const;

  EigenNormalMat CvToEigen(const Float3Image &input) const;

  PDPProjector::ConstPtr _projector_ptr = nullptr;

  bool _sobels_computed = false;
  float _kernel_thereshold = 1000.0f;  //< threshold for the kernel

  int _num_inliers = 0;
  int _min_num_inliers = 0;

  FloatImage _moving_depth;
  FloatImage _moving_gray_image;
  Float3Image _moving_cv_normals;
  IntImage _moving_indices;

  FloatImage _static_depth;
  FloatImage _static_gray_image;
  Float3Image _static_cv_normals;
  IntImage _static_indices;

  EigenNormalMat _static_normals;
  EigenNormalMat _static_normal_sobel_u;
  EigenNormalMat _static_normal_sobel_v;

  FloatImage _color_sobel_v;
  FloatImage _color_sobel_u;

  FloatImage _d_sobel_v;
  FloatImage _d_sobel_u;

  Float3Image _normal_sobel_u;
  Float3Image _normal_sobel_v;

  float _chi_inliers = 0.0f;
  float _chi_outliers = 0.0f;

  Eigen::Matrix3f _camera_matrix = Eigen::Matrix3f::Zero();

  bool _show_images = true;
  bool _converge_faster = true;

  ThingsINeedFromFixed** _fixed_thing;
  ThingsINeedFromMoving** _moving_thing;
  bool _use_things;
};
}
