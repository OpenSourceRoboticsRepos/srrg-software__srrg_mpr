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

using srrg_core::Float3Image;
using srrg_core::RawDepthImage;
using srrg_core::Float5Image;
using srrg_core::FloatImage;
using srrg_core::IntImage;
using srrg_core::UnsignedCharImage;
typedef std::vector<srrg_core::Float5Image> Float5ImageVector;
typedef std::vector<srrg_core::UnsignedCharImage> UnsignedCharImageVector;
typedef std::vector<srrg_core::IntImage> IntImageVector;
typedef std::vector<LevelParameters> LevelParametersVector;
typedef std::vector<Eigen::Matrix3f> CameraMatrixVector;

 
class PyramidCalculator {
  struct LevelWorkspace {
    std::vector<unsigned char> _gray_image_tmp_buffer;
    std::vector<unsigned char> _gray_image_buffer;
  };

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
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
  inline UnsignedCharImageVector maskVector() {return _mask_vector;}
  inline IntImageVector maskIntegralVector() {return _mask_integral_vector;}
  // do stuff
  void addLevelParameter(const int scale, const int iterations);
  inline void addLevelParameterVector(const LevelParametersVector& l_p_v) {
    _level_parameter_vector = l_p_v;
  }
  void computeDirectionVectorsImage();
  void scaleCameraMatrixVector();
  void prepareContainers();
  void computeMaskImage(UnsignedCharImage& mask_image, const FloatImage& depth_image);
  void compute();
  
  /* void computePointsImage(Float3Image& points_image, */
  /*                         const Float3Image& direction_vectors_image, */
  /*                         const FloatImage& depth_image); */

  bool inline valid() const {
    return _rows > 0 && _cols > 0 && _k_vec_computed;
  }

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
  Eigen::Matrix3f _K = Eigen::Matrix3f::Identity();  // camera_matrix
  int _rows = 0;
  int _cols = 0;
  srrg_core::FloatImage _depth_image;
  srrg_core::FloatImage _gray_image;

  UnsignedCharImageVector _mask_vector;
  IntImageVector _mask_integral_vector;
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
