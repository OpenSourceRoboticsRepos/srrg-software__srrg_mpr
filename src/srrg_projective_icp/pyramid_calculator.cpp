#include "pyramid_calculator.h"
#include <srrg_image_utils/depth_utils.h>
#include <srrg_image_utils/point_image_utils.h>

namespace srrg_projective_icp {
using namespace std;
// TODO: for my girls (Bartola and Igorine)
//
// this whole stuff sucks enormously from alignment point of view
// we fucking need to have the data aligned at 16 bytes
// if we want to ever use SSE
// 1. i would go for a complete refucktoring of
//    Float5image, by using srrg_types Array2D, where an item of the array
//    has all required fields (int, depth, normal, and derivatives)
// 2. reimplement the resize on this
// 3. reimplement a derivative (not SOBEL!!!!) on this structure
// ALL OF THE ABOVE AFTER THE PAPER
//
// .G

void foldFloat5Image(Float5Image& dest,
                     const FloatImage& intensity,
                     const FloatImage& depth,
                     const Float3Image& normals) {
  assert(intensity.size() == depth.size() &&
         intensity.size() == normals.size());
  int rows = intensity.rows;
  int cols = intensity.cols;
  dest.create(rows, cols);
  for (int r = 0; r < rows; ++r) {
    const float* intensity_ptr = intensity.ptr<const float>(r);
    const float* depth_ptr = depth.ptr<const float>(r);
    const cv::Vec3f* normals_ptr = normals.ptr<const cv::Vec3f>(r);
    srrg_core::Vec5f* dest_ptr = dest.ptr<srrg_core::Vec5f>(r);
    for (int c = 0; c < cols;
         ++c, ++intensity_ptr, ++depth_ptr, ++normals_ptr, ++dest_ptr) {
      srrg_core::Vec5f& point = *dest_ptr;
      const cv::Vec3f& n = *normals_ptr;
      point[0] = *intensity_ptr;
      point[1] = *depth_ptr;
      point[2] = n[0];
      point[3] = n[1];
      point[4] = n[2];
    }
  }
}

void unfoldFloat5Image(FloatImage& intensity,
                       FloatImage& depth,
                       Float3Image& normals,
                       const Float5Image& src) {
  int rows = src.rows;
  int cols = src.cols;
  intensity.create(rows, cols);
  depth.create(rows, cols);
  normals.create(rows, cols);

  for (int r = 0; r < rows; ++r) {
    float* intensity_ptr = intensity.ptr<float>(r);
    float* depth_ptr = depth.ptr<float>(r);
    cv::Vec3f* normals_ptr = normals.ptr<cv::Vec3f>(r);
    const srrg_core::Vec5f* src_ptr = src.ptr<const srrg_core::Vec5f>(r);
    for (int c = 0; c < cols;
         ++c, ++intensity_ptr, ++depth_ptr, ++normals_ptr, ++src_ptr) {
      const srrg_core::Vec5f& point = *src_ptr;
      cv::Vec3f& n = *normals_ptr;
      *intensity_ptr = point[0];
      *depth_ptr = point[1];
      n[0] = point[2];
      n[1] = point[3];
      n[2] = point[4];
    }
  }
}

void makeCloud(srrg_core::Cloud3D& cloud,
               const Float5Image& src,
               const Float3Image& direction_vectors,
               const UnsignedCharImage& mask = UnsignedCharImage()) {
  int rows = src.rows;
  int cols = src.cols;
  cloud.resize(rows * cols);
  int num_points = 0;
  for (int r = 0; r < rows; ++r) {
    const unsigned char* mask_ptr =
        mask.empty() ? 0 : mask.ptr<const unsigned char>(r);
    const srrg_core::Vec5f* src_ptr = src.ptr<const srrg_core::Vec5f>(r);
    const cv::Vec3f* dir_ptr = direction_vectors.ptr<const cv::Vec3f>(r);
    for (int c = 0; c < cols; ++c, ++src_ptr, ++dir_ptr) {
      const srrg_core::Vec5f& p = *src_ptr;
      if (!mask_ptr || !*mask_ptr) {
        srrg_core::RichPoint3D& cloud_point = cloud[num_points];
        Eigen::Map<const Eigen::Vector3f> dir(&((*dir_ptr)[0]));
        Eigen::Map<const Eigen::Vector3f> normal(&p[2]);
        const float& intensity = p[0];
        const float& depth = p[1];
        cloud_point = srrg_core::RichPoint3D(
            dir * depth, normal, 1.,
            Eigen::Vector3f(intensity, intensity, intensity));
        ++num_points;
      }

      if (mask_ptr) { ++mask_ptr; }
    }
  }
  if (num_points)
    cloud.resize(num_points);
  else
    cloud.clear();
}

PyramidCalculator::PyramidCalculator() {
  _normal_cross_region_size = 3;
  _normal_blur_region_size = 3;
  _min_depth = 0.3f;
  _max_depth = 10.f;
  _max_normal_endpoint_distance = 0.3;
}

PyramidCalculator::PyramidCalculator(const Eigen::Matrix3f& K)
    : PyramidCalculator() {
  setCameraMatrix(K);
}

void PyramidCalculator::checkImageSizes(
    const srrg_core::RawDepthImage& depth_image,
    const srrg_core::RGBImage& rgb_image) {
  if (depth_image.size() != cv::Size(_cols, _rows)) {
    cerr << depth_image.rows << "x" << depth_image.cols << endl;
    cerr << _rows << "x" << _cols << endl;
    throw std::runtime_error("depth image size mismatch");
  }
  if (rgb_image.size() != cv::Size(_cols, _rows)) {
    throw std::runtime_error("rgb image size mismatch");
  }
}

void PyramidCalculator::setImages(const srrg_core::RawDepthImage& depth_image,
                                  const srrg_core::RGBImage& rgb_image) {
  checkImageSizes(depth_image, rgb_image);
  // transform millimeters to meters
  _raw_depth_image = depth_image;
  _mask_image = ((depth_image == 0));
  srrg_core::growMaskImage(_mask_image, _mask_image, _normal_blur_region_size);

  _depth_image = _raw_depth_image * 1e-3f;
  // Convert rgb image to grayscale. First convert uint8_t to 1 channel,
  // then convert the 1 channel image to float type.
  cv::Mat gray_image;
  cv::cvtColor(rgb_image, gray_image, CV_RGB2GRAY);
  _gray_image = gray_image * (1. / 255);
}

void PyramidCalculator::addLevelParameter(const int s, const int it) {
  _level_parameter_vector.push_back(LevelParameters(s, it));
  _k_vec_computed = false;
  if (_debug) {
    std::cerr << "|PyramidCalculator|addLevelParameter(" << s << ", " << it
              << ")|" << std::endl;
  }
}

void PyramidCalculator::prepareContainers() {
  if (_k_vec_computed) { return; }
  if (_K == Eigen::Matrix3f::Identity() || _rows == 0 || _cols == 0) {
    throw std::runtime_error("Cannot prepare containers.");
  }

  size_t num_levels = _level_parameter_vector.size();
  _pyramid_levels.resize(num_levels);
  _direction_vectors_pyramid.resize(num_levels);
  for (size_t level_num = 0; level_num < num_levels; ++level_num) {
    const LevelParameters& param = _level_parameter_vector[level_num];
    PyramidLevel& level = _pyramid_levels[level_num];
    Float3Image& direction_image = _direction_vectors_pyramid[level_num];

    const float& camera_scaling = 1. / (float)param.scale;
    const float rows = camera_scaling * (float)_rows;
    const float cols = camera_scaling * (float)_cols;

    level = PyramidLevel(rows, cols);
    Eigen::Matrix3f& scaled_K = level.camera_matrix;
    scaled_K = _K;
    scaled_K.block<2, 3>(0, 0) *= camera_scaling;
    scaled_K.row(2) << 0, 0, 1;
    direction_image.create(rows, cols);
    srrg_core::initializePinholeDirections(direction_image, scaled_K);
  }
  _k_vec_computed = true;
  // compute image directions
  _direction_vectors_image.create(_rows, _cols);
  srrg_core::initializePinholeDirections(_direction_vectors_image, _K);
}

void PyramidCalculator::compute() {
  using namespace std;
  using namespace srrg_core;

  if (!_rows || !_cols) {
    throw std::runtime_error("brother, remember you are gonna die!");
  }
  double start_method = srrg_core::getTime();

  prepareContainers();

  // compute Points_Image, i.e. Float3Image containing for each pixel
  // a 3d vector with the 3d point coordinates
  Float3Image points_image;
  computePointsImage(points_image, _direction_vectors_image, _depth_image,
                     _min_depth, _max_depth);

  Float3Image normal_image, computed_normals;

  computeSimpleNormals(normal_image, points_image, _normal_cross_region_size,
                       _normal_cross_region_size,
                       _max_normal_endpoint_distance);

  normalBlur(computed_normals, normal_image, _normal_blur_region_size);

  Float5Image source_full_image;
  foldFloat5Image(source_full_image, _gray_image, _depth_image,
                  computed_normals);
  cv::Mat source_full_image_derivative_row, source_full_image_derivative_col;

  // iterate over _level_parameter_vector
  // double start_time = srrg_core::getTime();
  size_t num_levels = _pyramid_levels.size();
  for (size_t level_num = 0; level_num < num_levels; ++level_num) {
    PyramidLevel& pyr = _pyramid_levels[level_num];
    const Eigen::Matrix3f& K = pyr.camera_matrix;
    const float& fx = K(0, 0);
    const float& fy = K(1, 1);
    FloatImage& current_depth = pyr.depth;
    FloatImage& current_gray = pyr.gray;
    Float3Image& current_normals = pyr.normals;
    Float5Image& current_full_image = pyr.full;
    Float5Image& current_full_image_derivative_r = pyr.full_derivative_r;
    Float5Image& current_full_image_derivative_c = pyr.full_derivative_c;
    UnsignedCharImage& current_mask_image = pyr.mask;
    Cloud3D& current_cloud = pyr.cloud;
    const int scale = _level_parameter_vector[level_num].scale;
    if (scale != 1) {
      cv::Size level_size = current_gray.size();
      cv::resize(_gray_image, current_gray, level_size);
      cv::resize(_depth_image, current_depth, level_size);
      cv::resize(_mask_image, current_mask_image, level_size);
      Float3Image scaled_normals;
      cv::resize(computed_normals, scaled_normals, level_size);
      normalBlur(current_normals, scaled_normals,
                 _normal_cross_region_size / scale + 1);
      foldFloat5Image(current_full_image, current_gray, current_depth,
                      current_normals);
    } else {
      current_depth = _depth_image;
      current_gray = _gray_image;
      current_normals = computed_normals;
      current_full_image = source_full_image;
      current_mask_image = _mask_image;
    }

    cv::Sobel(current_full_image, current_full_image_derivative_r, CV_32F, 1, 0,
              3, 1, 0, cv::BORDER_DEFAULT);

    cv::Sobel(current_full_image, current_full_image_derivative_c, CV_32F, 0, 1,
              3, 1, 0, cv::BORDER_DEFAULT);

    makeCloud(current_cloud, current_full_image,
              _direction_vectors_pyramid[level_num], current_mask_image);

    if (_debug) {
      std::cerr << "|PyramidCalculator|compute|Sobel|done|" << std::endl;
    }

    if (_debug) { cv::waitKey(1); }
  }

  double end_method = srrg_core::getTime();
}

}  // namespace srrg_projective_icp
