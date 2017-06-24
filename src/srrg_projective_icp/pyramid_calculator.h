#pragma once
#include <iostream>
#include <srrg_nicp/base_projector.h>
#include <srrg_nicp/projective_aligner.h>
#include <srrg_system_utils/system_utils.h>
#include <vector>
//#include "normal_computer.h"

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
  struct LevelWorkspace {
    std::vector<unsigned char> _gray_image_tmp_buffer;
    std::vector<unsigned char> _gray_image_buffer;
  };

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  // c_tors
  PyramidCalculator();
  explicit PyramidCalculator(const Eigen::Matrix3f& K);
  // d_tors
  ~PyramidCalculator() {}

  // set
  inline void setCameraMatrix(const Eigen::Matrix3f& K_) {
    _K = K_;
    _cols = 2 * _K(0, 2);
    _rows = 2 * _K(1, 2);
  }

  inline void setRowsCols(const int rows, const int cols) {
    _rows = rows;
    _cols = cols;
  }

  inline void setNormalParams(int normal_window_size, int normal_blur_size) {
    _normal_window_size = normal_window_size;
    _normal_blur_size = normal_blur_size;
  }

  inline void setImages(const srrg_core::RawDepthImage& depth_image,
                        const srrg_core::RGBImage& rgb_image) {
    assertImageSizes(depth_image, rgb_image);
    // transform millimeters to meters
    _depth_image = depth_image / 1000.0f;
    // Convert rgb image to grayscale. First convert uint8_t to 1 channel,
    // then convert the 1 channel image to float type.
    cv::Mat gray_image;
    cv::cvtColor(rgb_image, gray_image, CV_RGB2GRAY);
    _gray_image = gray_image * (1. / 255);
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
  void compute();

  bool inline valid() const { return _rows > 0 && _cols > 0; }

  inline void assertImageSizes(const srrg_core::RawDepthImage& depth_image,
                               const srrg_core::RGBImage& rgb_image) {
    if (depth_image.rows != _rows) {
      std::string error_msg =
          "depth image rows: " + std::to_string(depth_image.rows) +
          " do not correspond to the rows of pyramid calculator: " +
          std::to_string(_rows);
      throw std::runtime_error(error_msg);
    }
    if (depth_image.cols != _cols) {
      std::string error_msg =
          "depth image rows: " + std::to_string(depth_image.cols) +
          " do not correspond to the rows of pyramid calculator: " +
          std::to_string(_cols);
      throw std::runtime_error(error_msg);
    }
    if (rgb_image.rows != _rows) {
      std::string error_msg =
          "rgb image rows: " + std::to_string(rgb_image.rows) +
          " do not correspond to the rows of pyramid calculator: " +
          std::to_string(_rows);
      throw std::runtime_error(error_msg);
    }
    if (rgb_image.cols != _cols) {
      std::string error_msg =
          "rgb image rows: " + std::to_string(rgb_image.cols) +
          " do not correspond to the rows of pyramid calculator: " +
          std::to_string(_cols);
      throw std::runtime_error(error_msg);
    }
  }

 private:
  void computeDirectionVectorsImage();

  static Float5Image mergeImages(const FloatImage& gray_image,
                                 const FloatImage& depth_image,
                                 const Float3Image& normals);

  static inline Eigen::Matrix3f scaleK(const Eigen::Matrix3f& K, int scale) {
    float camera_scaling = 1.0f / scale;
    Eigen::Matrix3f scaled_K = K;
    scaled_K.block<2, 3>(0, 0) *= camera_scaling;
    scaled_K.row(2) << 0, 0, 1;
    return scaled_K;
  }

  Eigen::Matrix3f _K = Eigen::Matrix3f::Identity();  // camera_matrix
  int _rows = 0;
  int _cols = 0;
  FloatImage _depth_image;
  FloatImage _gray_image;

  Float5ImageVector _full_image_vector;
  Float5ImageVector _full_image_derivative_r_vector;
  Float5ImageVector _full_image_derivative_c_vector;
  CameraMatrixVector _K_vec;
  Float3Image _direction_vectors_image;

  LevelParametersVector _level_parameter_vector;
  bool _debug = false;

  int _normal_blur_size = 5;
  int _normal_window_size = 5;
};

}  // namespace srrg_projective_icp
