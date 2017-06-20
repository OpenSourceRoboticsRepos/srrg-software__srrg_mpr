#include "pyramid_calculator.h"
#include <srrg_image_utils/point_image_utils.h>

namespace srrg_projective_icp {

PyramidCalculator::PyramidCalculator() {}

PyramidCalculator::PyramidCalculator(const Eigen::Matrix3f& K)
    : PyramidCalculator() {
  setCameraMatrix(K);
}

void PyramidCalculator::setDebug(const bool debug) { _debug = debug; }

void PyramidCalculator::addLevelParameter(const int s, const int it) {
  _level_parameter_vector.push_back(LevelParameters(s, it));
}

void PyramidCalculator::computeDirectionVectorsImage() {
  if (_debug) {
    std::cerr << "|PyramidCalculator|computeDirectionVectorsImage|";
  }
  _direction_vectors_image.create(_rows, _cols);
  const Eigen::Matrix3f Ki = _K.inverse();
  for (int r = 0; r < _rows; ++r) {
    cv::Vec3f* row_ptr = _direction_vectors_image.ptr<cv::Vec3f>(r);
    for (int c = 0; c < _cols; ++c, ++row_ptr) {
      // cv::Vec3f& image_pixel = *row_ptr;
      const Eigen::Vector3f direction = Ki * Eigen::Vector3f(c, r, 1);
      *row_ptr = cv::Vec3f(direction(0), direction(1), direction(2));
    }
  }
}

Float5Image PyramidCalculator::mergeImages(const FloatImage& gray_image,
                                           const FloatImage& depth_image,
                                           const Float3Image& normals) {
  std::vector<cv::Mat> splitted_normals;
  cv::split(normals, splitted_normals);

  std::vector<cv::Mat> to_merge;
  to_merge.resize(5);
  to_merge[0] = gray_image;
  to_merge[1] = depth_image;
  to_merge[2] = splitted_normals[0];
  to_merge[3] = splitted_normals[1];
  to_merge[4] = splitted_normals[2];
  cv::Mat full_image;
  cv::merge(to_merge, full_image);
  return full_image;
}

void PyramidCalculator::compute() {
  using namespace std;
  using namespace srrg_core;

  if (!_rows || !_cols) {
    throw std::runtime_error("Cannot compute pyramid. rows or cols is 0.");
  }
  computeDirectionVectorsImage();
  // prepareContainers();
  // compute Points_Image, i.e. Float3Image containing for each pixel
  // a 3d vector with the 3d point coordinates
  Float3Image points_image;
  computePointsImage(points_image, _direction_vectors_image, _depth_image, 0.1,
                     10);
  Float3Image normal_image, computed_normals;
  int normal_region_size = 3;
  int normal_blur_size = 3;

  computeSimpleNormals(normal_image, points_image, normal_region_size,
                       normal_region_size, 0.3);
  normalBlur(computed_normals, normal_image, normal_blur_size,
             normal_blur_size);
  Float5Image full_image = PyramidCalculator::mergeImages(
      _gray_image, _depth_image, computed_normals);

  Float5Image full_image_derivative_row;
  Float5Image full_image_derivative_col;

  cv::Sobel(full_image, full_image_derivative_row, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_REFLECT101);
  cv::Sobel(full_image, full_image_derivative_col, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_REFLECT101);

  _full_image_vector.clear();
  _full_image_derivative_r_vector.clear();
  _full_image_derivative_c_vector.clear();
  _K_vec.clear();
  for (const auto& level_param : _level_parameter_vector) {
    if (level_param.scale == 1) {
      // no need to do much here
      _full_image_vector.push_back(full_image);
      _full_image_derivative_r_vector.push_back(full_image_derivative_row);
      _full_image_derivative_c_vector.push_back(full_image_derivative_col);
      _K_vec.push_back(_K);
      continue;
    }
    // scale with current parameter and fill vector
    int scaled_rows = full_image.rows / level_param.scale;
    int scaled_cols = full_image.cols / level_param.scale;
    int interpolation = cv::INTER_AREA;
    Float5Image scaled_img = Float5Image::zeros(scaled_rows, scaled_cols);
    cv::resize(full_image, scaled_img, scaled_img.size(), 0, 0, interpolation);
    Float5Image scaled_row_derivative_img =
        Float5Image::zeros(scaled_rows, scaled_cols);
    cv::resize(full_image_derivative_row, scaled_row_derivative_img,
               scaled_row_derivative_img.size(), 0, 0, interpolation);
    Float5Image scaled_col_derivative_img =
        Float5Image::zeros(scaled_rows, scaled_cols);
    cv::resize(full_image_derivative_col, scaled_col_derivative_img,
               scaled_col_derivative_img.size(), 0, 0, interpolation);
    // add these to vector
    _full_image_vector.push_back(scaled_img);
    _full_image_derivative_r_vector.push_back(scaled_row_derivative_img);
    _full_image_derivative_c_vector.push_back(scaled_col_derivative_img);
    _K_vec.push_back(PyramidCalculator::scaleK(_K, level_param.scale));
  }
}

}  // namespace srrg_projective_icp
