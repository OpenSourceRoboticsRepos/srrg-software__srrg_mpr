#include "pyramid_calculator.h"
//#include "normal_computer.h"
#include <srrg_image_utils/point_image_utils.h>

// uncomment to visualize the derivatives(Sobel)
//#define __CHECK_DERIVATIVES__

namespace srrg_projective_icp {
/*
  base ctor
*/
PyramidCalculator::PyramidCalculator() {}

/*
  another ctor
*/
PyramidCalculator::PyramidCalculator(const Eigen::Matrix3f& K)
    : PyramidCalculator() {
  setCameraMatrix(K);
}

/*
  set debug Mode
*/
void PyramidCalculator::setDebug(const bool debug) { _debug = debug; }

/*
  addLevelParameter, trigger the recomputation of pyramids
  if called online
*/
void PyramidCalculator::addLevelParameter(const int s, const int it) {
  _level_parameter_vector.push_back(LevelParameters(s, it));
  _k_vec_computed = false;
  if (_debug) {
    std::cerr << "|PyramidCalculator|addLevelParameter(" << s << ", " << it
              << ")|" << std::endl;
  }
}

/*
  computeDIrectionVectorsImage
  compute the direction_vector_image at highest resolution
*/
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
  if (_debug) { std::cerr << "done|" << std::endl; }
}

void PyramidCalculator::prepareContainers() {
  if (_k_vec_computed) { return; }
  if (_K == Eigen::Matrix3f::Identity() || _rows == 0 || _cols == 0) {
    throw std::runtime_error("Cannot prepare containers.");
  }
  // compute image directions
  computeDirectionVectorsImage();
  // compute cameraMatrix scaling and alloc images space
  scaleCameraMatrixVector();
}

// void PyramidCalculator::computeMaskImage(IntImage& mask_image,
//                                          const FloatImage& depth_image) {
//   const int rows = depth_image.rows;
//   const int cols = depth_image.cols;
//   mask_image.create(rows, cols);
//   mask_image = 0;

//   for (int r = 0; r < rows; ++r) {
//     const float* depth_image_ptr = depth_image.ptr<float>(r);
//     int* mask_image_ptr = mask_image.ptr<int>(r);
//     for (int c = 0; c < cols; ++c, ++depth_image_ptr, ++mask_image_ptr) {
//       // std::cerr << "d: " << *depth_image_ptr << std::endl;
//       if (*depth_image_ptr < 0.01f) { *mask_image_ptr = 1; }
//     }
//   }
// }

void PyramidCalculator::computeMaskImage(UnsignedCharImage& mask_image,
                                         const FloatImage& depth_image) {

  int rows = depth_image.rows;
  int cols = depth_image.cols;
  
  mask_image.create(rows, cols);
  mask_image = 0;

  for(int r = 0; r < rows; ++r){
    for(int c =0; c < cols; ++c){
      const float depth = depth_image.at<float>(r,c);
      if(depth < 0.01f){
	mask_image.at<unsigned char>(r,c) = 1;
	//	std::cerr << "x";
      }
    }
  }
  
  // for (int r = 0; r < rows; ++r) {
  //   const float* depth_ptr = depth_image.ptr<float>(r);
  //   int* mask_ptr = mask_image.ptr<int>(r);
  //   for (int c = 0; c < cols; ++c, ++mask_ptr, ++depth_ptr) {
  //     if(*depth_ptr < 0.01f) *mask_ptr = 1;
  //   }
  // }
  //  cv::waitKey(0);
}

void PyramidCalculator::scaleCameraMatrixVector() {
  if (_debug) { std::cerr << "|PyramidCalculator|scaleCameraMatrixVector|"; }

  // containers
  Float5Image full_image;
  Float5Image full_image_derivative_row;
  Float5Image full_image_derivative_col;
  IntImage mask_image;
  IntImage mask_integral_image;

  _K_vec.clear();
  _full_image_vector.clear();
  _full_image_derivative_r_vector.clear();
  _full_image_derivative_c_vector.clear();
  _mask_vector.clear();
  _mask_integral_vector.clear();

  LevelParametersVector::iterator lp_it;
  for (lp_it = _level_parameter_vector.begin();
       lp_it != _level_parameter_vector.end(); ++lp_it) {
    const float& camera_scaling = 1. / (float)lp_it->scale;

    const float rows = camera_scaling * (float)_rows;
    const float cols = camera_scaling * (float)_cols;
    full_image.create(rows, cols);
    _full_image_vector.push_back(full_image);
    full_image_derivative_row.create(rows, cols);
    _full_image_derivative_r_vector.push_back(full_image_derivative_row);
    full_image_derivative_col.create(rows, cols);
    _full_image_derivative_c_vector.push_back(full_image_derivative_col);
    mask_image.create(rows, cols);
    _mask_vector.push_back(mask_image);
    mask_integral_image.create(rows, cols);
    _mask_integral_vector.push_back(mask_integral_image);

    Eigen::Matrix3f scaled_K = _K;
    scaled_K.block<2, 3>(0, 0) *= camera_scaling;
    scaled_K(0, 2) = .5 * cols;
    scaled_K(1, 2) = .5 * rows;
    scaled_K.row(2) << 0, 0, 1;

    _K_vec.push_back(scaled_K);
  }

  _k_vec_computed = true;
  if (_debug) { std::cerr << "done|" << std::endl; }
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
  computePointsImage(points_image, _direction_vectors_image, _depth_image, 0.1,
                     10);
  // cv::imshow("points_image", points_image);

  Float3Image normal_image, computed_normals;
  int normal_region_size = 3;
  int normal_blur_size = 3;

  computeSimpleNormals(normal_image, points_image, normal_region_size,
                       normal_region_size, 0.3);
  // cv::imshow("normals_before_blur", normal_image);

  normalBlur(computed_normals, normal_image, normal_blur_size,
             normal_blur_size);
  // cv::imshow("normals_after_blur", computed_normals);

  std::vector<cv::Mat> splitted_normals;
  cv::split(computed_normals, splitted_normals);

  std::vector<cv::Mat> to_merge;
  to_merge.resize(5);
  to_merge[0] = _gray_image;
  to_merge[1] = _depth_image;
  to_merge[2] = splitted_normals[0];
  to_merge[3] = splitted_normals[1];
  to_merge[4] = splitted_normals[2];
  cv::Mat source_full_image;
  cv::merge(to_merge, source_full_image);

  cv::Mat source_full_image_derivative_row, source_full_image_derivative_col;

  cv::Sobel(source_full_image, source_full_image_derivative_row, CV_32F, 1, 0,
            3, 1, 0, cv::BORDER_DEFAULT);
  cv::Sobel(source_full_image, source_full_image_derivative_col, CV_32F, 0, 1,
            3, 1, 0, cv::BORDER_DEFAULT);

  // compute mask based on depth
  UnsignedCharImage source_mask_image;
  computeMaskImage(source_mask_image, _depth_image);

  // iterate over _level_parameter_vector
  LevelParametersVector::iterator lp_it = _level_parameter_vector.begin();
  Float5ImageVector::iterator full_img_it = _full_image_vector.begin();
  Float5ImageVector::iterator full_img_der_r_it =
      _full_image_derivative_r_vector.begin();
  Float5ImageVector::iterator full_img_der_c_it =
      _full_image_derivative_c_vector.begin();
  CameraMatrixVector::iterator k_it = _K_vec.begin();
  UnsignedCharImageVector::iterator mask_it = _mask_vector.begin();
  IntImageVector::iterator mask_integral_it = _mask_integral_vector.begin();

  // double start_time = srrg_core::getTime();
  for (; lp_it != _level_parameter_vector.end();
       ++lp_it, ++full_img_it, ++full_img_der_r_it, ++full_img_der_c_it, ++k_it,
       ++mask_it, ++mask_integral_it) {
    const Eigen::Matrix3f& k = (*k_it);
    const float& fx = k(0, 0);
    const float& fy = k(1, 1);
    Float5Image& full_image = (*full_img_it);
    Float5Image& full_image_derivative_r = (*full_img_der_r_it);
    Float5Image& full_image_derivative_c = (*full_img_der_c_it);
    UnsignedCharImage& current_mask_image = (*mask_it);
    IntImage& current_mask_integral_image = (*mask_integral_it);

    if (lp_it->scale != 1) {
      cv::resize(source_full_image, full_image, full_image.size(), fx, fy);
      cv::resize(source_full_image_derivative_row, full_image_derivative_r,
                 full_image_derivative_r.size(), fx, fy);
      cv::resize(source_full_image_derivative_col, full_image_derivative_c,
                 full_image_derivative_c.size(), fx, fy);

      cv::resize(source_mask_image, current_mask_image, current_mask_image.size(), fx, fy);
      // sucks,but on IntImage the resize complains
      // std::vector<cv::Mat> puttanaEva;
      // cv::split(full_image, puttanaEva);
      // computeMaskImage(current_mask_image, puttanaEva[1]);
      //      cv::integral(current_mask_image, current_mask_integral_image, CV_32S);

    } else {
      full_image = source_full_image;
      full_image_derivative_r = source_full_image_derivative_row;
      full_image_derivative_c = source_full_image_derivative_col;
      current_mask_image = source_mask_image;
    }
      cv::integral(current_mask_image, current_mask_integral_image, CV_32S);

// std::vector<FloatImage> resplitted_img, normal_vector(3);
// cv::split(full_image, resplitted_img);
// Float3Image recomputed_normal;
// normal_vector[0] = resplitted_img[2];
// normal_vector[1] = resplitted_img[3];
// normal_vector[2] = resplitted_img[4];
// cv::merge(normal_vector, recomputed_normal);
// Float3Image tmp_normal;

// srrg_core::normalBlur(tmp_normal, recomputed_normal, 3, 3);
// cv::split(tmp_normal, normal_vector);
// resplitted_img[2] =  normal_vector[0];
// resplitted_img[3] =  normal_vector[1];
// resplitted_img[4] =  normal_vector[2];
// cv::merge(resplitted_img, full_image);

// for (int r = 0; r < full_image.rows; ++r) {
//   srrg_core::Vec5f* full_image_ptr = full_image.ptr<srrg_core::Vec5f>(r);
//   for (int c = 0; c < full_image.cols; ++c, ++full_image_ptr) {
// 	srrg_core::Vec5f& p = *full_image_ptr;
// 	Eigen::Map<Eigen::Vector3f> normal( &p[2]);
// 	if (normal.squaredNorm()>0.1) {
// 	  normal.normalize();
// 	} else {
// 	  p[1]=0;
// 	}
//   }
// }

// //compute Derivatives
// //(u == r) (v == c)
// cv::Sobel(full_image, (*full_img_der_r_it), CV_32F, 1, 0, 3, 1, 0,
//           cv::BORDER_DEFAULT);
// cv::Sobel(full_image, (*full_img_der_c_it), CV_32F, 0, 1, 3, 1, 0,
//           cv::BORDER_DEFAULT);

#ifdef __CHECK_DERIVATIVES__
    std::vector<cv::Mat> splitted_sobel_r, splitter_normal_sobel_r(3);
    cv::split(*full_img_der_r_it, splitted_sobel_r);
    splitter_normal_sobel_r[0] = splitted_sobel_r[2];
    splitter_normal_sobel_r[1] = splitted_sobel_r[3];
    splitter_normal_sobel_r[2] = splitted_sobel_r[4];
    Float3Image sobel_normals_r;
    cv::merge(splitter_normal_sobel_r, sobel_normals_r);
    cv::imshow("Sobel ROW intensity", splitted_sobel_r[0]);
    cv::imshow("Sobel ROW depth", splitted_sobel_r[1]);
    cv::imshow("Sobel ROW normals", sobel_normals_r);

    std::vector<cv::Mat> splitted_sobel_c, splittec_nocmal_sobel_c(3);
    cv::split(*full_img_der_c_it, splitted_sobel_c);
    splittec_nocmal_sobel_c[0] = splitted_sobel_c[2];
    splittec_nocmal_sobel_c[1] = splitted_sobel_c[3];
    splittec_nocmal_sobel_c[2] = splitted_sobel_c[4];
    Float3Image sobel_nocmals_c;
    cv::merge(splittec_nocmal_sobel_c, sobel_nocmals_c);
    cv::imshow("Sobel COL intensity", splitted_sobel_c[0]);
    cv::imshow("Sobel COL depth", splitted_sobel_c[1]);
    cv::imshow("Sobel COL normals", sobel_nocmals_c);

    cv::waitKey(0);
#endif

    if (_debug) {
      std::cerr << "|PyramidCalculator|compute|Sobel|done|" << std::endl;
    }

    if (_debug) { cv::waitKey(1); }
  }

  double end_method = srrg_core::getTime();
  // printf("sfaccimme time: %lf\n", end_method - start_method);

  // double end_time = srrg_core::getTime();
  // printf("scaling time: %lf\n", end_time-start_time);
}

}  // namespace srrg_projective_icp
