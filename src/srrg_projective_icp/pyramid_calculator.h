#pragma once
#include <iostream>
#include <srrg_nicp/base_projector.h>
#include <srrg_nicp/projective_aligner.h>
#include <vector>

namespace srrg_projective_icp {

struct LevelParameters {
  LevelParameters(int s = 1, int it = 10) {
    scale = s;
    iterations = it;
  }
  int scale;
  int iterations;
};

typedef std::vector<srrg_core::Float5Image> Float5ImageVector;
typedef std::vector<LevelParameters> LevelParametersVector;
typedef std::vector<Eigen::Matrix3f> CameraMatrixVector;
using srrg_core::Float3Image;
using srrg_core::RawDepthImage;
using srrg_core::Float5Image;
using srrg_core::FloatImage;

class PyramidCalculator {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

 public:
  // c_tors
  PyramidCalculator();
  PyramidCalculator(const Eigen::Matrix3f& K);
  // d_tors
  ~PyramidCalculator() {}

  // set
  inline void setCameraMatrix(const Eigen::Matrix3f& K_) {
    _K = K_;
    _cols = 2 * _K(0, 2);
    _rows = 2 * _K(1, 2);
    if (_debug) std::cerr << "|PyramidCalculator|setCameraMatrix|" << std::endl;
  }
  inline void setRowsCols(const int rows, const int cols) {
    _rows = rows;
    _cols = cols;
    if (_debug) std::cerr << "|PyramidCalculator|setRowsCols|" << std::endl;
  }
  inline void setImages(srrg_core::RawDepthImage* depth_image,
                        srrg_core::RGBImage* rgb_image) {
    _depth_image = depth_image;
    _rgb_image = rgb_image;
  }
  void setDebug(const bool debug);

  // get
  inline Eigen::Matrix3f K() { return _K; }
  inline LevelParametersVector levelParametersVector() {
    return _level_parameter_vector;
  }
  inline CameraMatrixVector cameraMatrixVector() { return _K_vec; }
  inline Float5ImageVector fullImageVector() { return _full_image_vector; }
  inline Float5ImageVector fullImageDerivativeRowVector() {
    return _full_image_derivative_r_vector;
  }
  inline Float5ImageVector fullImageDerivativeColVector() {
    return _full_image_derivative_c_vector;
  }

  // do stuff
  void addLevelParameter(const int scale, const int iterations);
  inline void addLevelParameterVector(const LevelParametersVector& l_p_v) {
    _level_parameter_vector = l_p_v;
  }
  void computeDirectionVectorsImage();
  void scaleCameraMatrixVector();
  void prepareContainers();
  void compute();
  void computePointsImage(Float3Image& points_image,
                          const Float3Image& direction_vectors_image,
                          const FloatImage& depth_image);

  bool inline valid() const {
    return _rows > 0 && _cols > 0 && _depth_image && _rgb_image &&
           _k_vec_computed;
  }

 private:
  Eigen::Matrix3f _K = Eigen::Matrix3f::Identity();  // camera_matrix
  int _rows = 0;
  int _cols = 0;
  srrg_core::RawDepthImage* _depth_image = nullptr;
  srrg_core::RGBImage* _rgb_image = nullptr;

  Float5ImageVector _full_image_vector;
  Float5ImageVector _full_image_derivative_r_vector;
  Float5ImageVector _full_image_derivative_c_vector;
  CameraMatrixVector _K_vec;
  bool _k_vec_computed = false;
  Float3Image _direction_vectors_image;

  LevelParametersVector _level_parameter_vector;

  bool _debug = false;
};
}
