#pragma once
#include "cloud_sparsifier.h"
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

class MinimalSolver {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  using Cloud=srrg_core::Cloud3D;
  
 public:
  MinimalSolver();
  ~MinimalSolver() {}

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
  inline void setMaskImages(const UnsignedCharImage& mask_image,
                            const IntImage& mask_integral_image) {
    _mask_image = mask_image;
    _mask_integral_image = mask_integral_image;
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
  }
  
  // get
  inline Eigen::Isometry3f T() { return _T; }
  inline Float5Image channelErrorImage() { if(!_generate_error_image)
      throw std::runtime_error(
          "...maybe before you should generate the images...wtf\n");
    return _channel_error_image;
  }

  // do stuff
  inline void resetT() { _T = Eigen::Isometry3f::Identity(); }
  void compute();

 protected:
  void linearize();
  void linearize(Matrix6f& H, Vector6f& b, size_t min_index, size_t max_index);

  bool frocioPoint(const int row, const int col, const int range = 3);
  
  bool errorAndJacobian(int& irow,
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

  UnsignedCharImage _mask_image;
  IntImage _mask_integral_image;
  Float5Image _full_image;
  Float5Image _derivative_rows;
  Float5Image _derivative_cols;
  srrg_core::Cloud3D _cloud;

  float _omega_intensity;
  float _omega_depth;
  float _omega_normal;

  
  //debug vars
  bool _verbose;
  bool _generate_error_image;
  bool _mask_images_set;

  FloatImage _error_image;
  Float5Image _channel_error_image;
  
};
}
