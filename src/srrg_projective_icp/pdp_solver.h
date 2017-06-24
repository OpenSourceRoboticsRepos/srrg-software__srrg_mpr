#pragma once
#include "pyramid_calculator.h"
#include <iostream>

namespace srrg_projective_icp {

using srrg_core::RichPoint3D;
typedef Eigen::Matrix<float, 5, 1> Vector5f;
typedef Eigen::Matrix<float, 2, 6> Matrix2_6f;
typedef Eigen::Matrix<float, 5, 6> Matrix5_6f;
typedef Eigen::Matrix<float, 5, 2> Matrix5_2f;
using srrg_core::Matrix6f;
using srrg_core::Vector6f;
using srrg_core::Vec5f;

  /*
    TODO: @ ladies
    here i ignore the occlusions. We would need a proper Z buffer
    Me is thiking on how to put it in.
    
    We can't avoid double iteration on points
    unless we implement a subtraction policy from H, that would require
    bookkeeoing what we added. Complex.

    Solution: 
    two passes, and cache the computed quantities (T*p, R*n, predicted_image_point) 
    1st pass: point decimation
    2nd pass: J calculation on surviving points, with less 
    branch prediction hurting  checks

    .G
   */

class PDPSolver {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  using Cloud=srrg_core::Cloud3D;
  
 public:
  enum MeasurementStatus {
    Good=0x00,
    Outside=0x01,
    DepthOutOfRange=0x02,
    Masked=0x03,
    DepthError=0x4,
    DepthDerivative=0x5,
    NormalDerivative=0x6
  };

  PDPSolver();
  ~PDPSolver() {}
  inline int rows() const { return _rows; }
  inline int cols() const { return _cols; }
  
  // set
  inline void setFullImage(const Float5Image& full_image) {
    _full_image = full_image;
    _rows = _full_image.rows;
    _cols = _full_image.cols;
  }
  inline void setDerivativeRows(const Float5Image& derivative_rows) {
    _derivative_rows = derivative_rows;
  }
  inline void setDerivativeCols(const Float5Image& derivative_cols) {
    _derivative_cols = derivative_cols;
  }
  inline void setMask(const UnsignedCharImage& mask_image) {
    _mask_image = mask_image;
    _mask_images_set = true;
  }
  inline void setCloud(const Cloud& cloud) { _cloud = cloud; }
  inline void setCameraMatrix(const Eigen::Matrix3f& camera_matrix) {
    _camera_matrix = camera_matrix;
  }
  inline void setMinMaxDepth(const float& min_depth, const float& max_depth) {
    _min_depth = min_depth;
    _max_depth = max_depth;
  }
  inline void setDamping(const float& damping) { _damping = damping; }
  inline void setVerbosity(bool verbosity) {_verbose = verbosity;}
  inline void setChannelErrorGeneration() {_generate_error_image = true;}
  inline void setOmegas(const float& intensity,
                        const float& depth,
                        const float& normal) {
    _omega_intensity = intensity;
    _omega_depth = depth;
    _omega_normal = normal;
    _omega_normal_sqrt=std::sqrt(_omega_intensity);
    _omega_depth_sqrt=std::sqrt(_omega_depth);
    _omega_normal_sqrt=std::sqrt(_omega_normal);
  }
  
  // get
  inline Eigen::Isometry3f T() { return _T; }

  inline Float5Image channelErrorImage() {
    if(!_generate_error_image)
      throw std::runtime_error(
          "...maybe before you should generate the images...wtf\n");
    return _channel_error_image;
  }

  // do stuff
  inline void setT(const Eigen::Isometry3f T_=Eigen::Isometry3f::Identity()) {
    _T = T_;
  }
  
  void compute();

  inline float totalError() const  {return _total_error;}
  inline float numInliers() const {return _num_inliers;}

  const int* stats() const {return _stats;}
  inline double timeJacobian() const { return _time_jacobian; }
  inline double timeLinearize() const { return _time_linearize; }

protected:
  
  void linearize();
  
  MeasurementStatus errorAndJacobian(int& irow,
                        int& icol,
                        Vector5f& error,
                        Matrix5_6f& jacobian,
                        const RichPoint3D& full_point);

 private:
  Eigen::Isometry3f _T;

  int _rows;
  int _cols;
  Eigen::Matrix3f _camera_matrix;

  Matrix6f _H;
  Vector6f _b;

  float _max_depth;
  float _min_depth;
  float _damping;
  float _total_error;
  int _num_inliers;
  
  UnsignedCharImage _mask_image;
  Float5Image _full_image;
  Float5Image _derivative_rows;
  Float5Image _derivative_cols;
  srrg_core::Cloud3D _cloud;

  float _omega_intensity, _omega_intensity_sqrt;
  float _omega_depth, _omega_depth_sqrt;
  float _omega_normal, _omega_normal_sqrt;

  float _depth_error_threshold;
  float _depth_derivative_threshold;
  float _normal_derivative_threshold;
  float _max_chi_threshold;
  //debug vars
  bool _verbose;
  bool _generate_error_image;
  bool _mask_images_set;

  FloatImage _error_image;
  Float5Image _channel_error_image;
  int _stats[7];
  double _time_jacobian;
  double _time_linearize;
};
}
