#include "pyramid_calculator.h"

namespace srrg_projective_icp {

#define DEBUG_MODE true
  
using srrg_core::Float5Image;

// from srrg_nicp
inline void computeSimpleNormals(Float3Image& normalImage,
                                 const Float3Image& pointImage,
                                 int xgap,
                                 int ygap,
                                 float max_distance = 0.1) {
  if(DEBUG_MODE) {
    std::cerr << "|computeSimpleNormals|";
  }
  normalImage.create(pointImage.rows, pointImage.cols);
  normalImage = cv::Vec3f(0, 0, 0);
  max_distance *= max_distance;
  for (int r = ygap; r < normalImage.rows - ygap; r++) {
    for (int c = xgap; c < normalImage.cols - xgap; c++) {
      const cv::Vec3f& _p = pointImage.at<cv::Vec3f>(r - ygap, c - xgap);
      if (norm(_p) == 0) continue;
      Eigen::Vector3f p(_p[0], _p[1], _p[2]);
      const cv::Vec3f& _px = pointImage.at<cv::Vec3f>(r - ygap, c + xgap);
      if (norm(_px) == 0) continue;
      Eigen::Vector3f px(_px[0], _px[1], _px[2]);
      const cv::Vec3f& _py = pointImage.at<cv::Vec3f>(r + ygap, c - xgap);
      if (norm(_py) == 0) continue;
      Eigen::Vector3f py(_py[0], _py[1], _py[2]);
      Eigen::Vector3f dx = px - p;
      Eigen::Vector3f dy = py - p;
      if (dx.squaredNorm() > max_distance || dy.squaredNorm() > max_distance)
        continue;

      Eigen::Vector3f n = dy.cross(dx);
      n.normalize();
      if (n.dot(p) > 0) n = -n;
      normalImage.at<cv::Vec3f>(r, c) = cv::Vec3f(n.x(), n.y(), n.z());
    }
  }
  if(DEBUG_MODE) {
    std::cerr << "done|" << std::endl;
  }
}

// from srrg_nicp
inline void normalBlur(Float3Image& dest,
                       const Float3Image& src,
                       int window,
                       int start) {
  if(DEBUG_MODE) {
    std::cerr << "|normalBlur|";
  }
  dest.create(src.rows, src.cols);
  dest = cv::Vec3f(0, 0, 0);
  for (int r = start + window; r < dest.rows - start - window; r++) {
    for (int c = start + window; c < dest.cols - start - window; c++) {
      cv::Vec3f n(0, 0, 0);
      for (int rr = -window; rr <= window; rr++) {
        for (int cc = -window; cc <= window; cc++) {
          n += src.at<cv::Vec3f>(r + rr, c + cc);
        }
      }
      float norm = n.dot(n);
      if (norm > 0) { n *= (1. / sqrt(norm)); }
      dest.at<cv::Vec3f>(r, c) = n;
    }
  }
  if(DEBUG_MODE) {
    std::cerr << "done|" << std::endl;
  }
}

PyramidCalculator::PyramidCalculator() {
  _K = Eigen::Matrix3f::Identity();
  _rows = 0;
  _cols = 0;
  _depth_image = 0;
  _rgb_image = 0;
  _full_image_vector.clear();
  _full_image_derivative_r_vector.clear();
  _full_image_derivative_c_vector.clear();
  _level_parameter_vector.clear();
  _K_vec.clear();
  _k_vec_computed = false;
  _debug = false;
}

PyramidCalculator::PyramidCalculator(const Eigen::Matrix3f& K) {
  PyramidCalculator();
  setCameraMatrix(K);
}

void PyramidCalculator::setDebug(const bool debug) {
  _debug = debug;
}

void PyramidCalculator::addLevelParameter(const int s, const int it) {
  _level_parameter_vector.push_back(LevelParameters(s, it));
  _k_vec_computed = false;
  if(_debug){
    std::cerr << "|PyramidCalculator|addLevelParameter(" << s << ", " << it
              << ")|" << std::endl;
  }
}

void PyramidCalculator::computeDirectionVectorsImage() {
  if(_debug){
    std::cerr << "|PyramidCalculator|computeDirectionVectorsImage|";
  }
  _direction_vectors_image.create(_rows, _cols);
  const Eigen::Matrix3f Ki = _K.inverse();
  for (int r = 0; r < _rows; ++r) {
    cv::Vec3f* row_ptr = _direction_vectors_image.ptr<cv::Vec3f>(r);
    for (int c = 0; c < _cols; ++c, ++row_ptr) {
      //cv::Vec3f& image_pixel = *row_ptr;
      const Eigen::Vector3f direction = Ki * Eigen::Vector3f(c, r, 1);
      *row_ptr = cv::Vec3f(direction(0), direction(1), direction(2));
    }
  }
  if(_debug){
    std::cerr << "done|" << std::endl;
  }
}

/*
  This method pre-computes a set of camera matrix
  AND compute the image directions (full resolution only?)
  AND initializes the image containers(full && derivatives) given the levels
 */
void PyramidCalculator::scaleCameraMatrixVector() {
  if (_k_vec_computed) return;
  if (_K == Eigen::Matrix3f::Identity() || _rows == 0 || _cols == 0)
    throw std::runtime_error("Leona', nun capisc nient!");

  if(_debug){
    std::cerr << "|PyramidCalculator|scaleCameraMatrixVector|";
  }
  
  // compute image directions
  computeDirectionVectorsImage();

  // containers
  Float5Image full_image;
  Float5Image full_image_derivative_row;
  Float5Image full_image_derivative_col;

  _K_vec.clear();
  _full_image_vector.clear();
  _full_image_derivative_r_vector.clear();
  _full_image_derivative_c_vector.clear();

  LevelParametersVector::iterator lp_it;
  for (lp_it = _level_parameter_vector.begin();
       lp_it != _level_parameter_vector.end(); ++lp_it) {
    const float& camera_scaling = 1. / (float)(*lp_it).scale;

    const float rows = camera_scaling * (float)_rows;
    const float cols = camera_scaling * (float)_cols;

    full_image.create(rows, cols);
    _full_image_vector.push_back(full_image);
    full_image_derivative_row.create(rows, cols);
    _full_image_derivative_r_vector.push_back(full_image_derivative_row);
    full_image_derivative_col.create(rows, cols);
    _full_image_derivative_c_vector.push_back(full_image_derivative_col);

    Eigen::Matrix3f scaled_K = _K;
    scaled_K.block<2, 3>(0, 0) *= camera_scaling;
    scaled_K(0, 2) = .5 * cols;
    scaled_K(1, 2) = .5 * rows;
    scaled_K.row(2) << 0, 0, 1;

    _K_vec.push_back(scaled_K);
  }

  _k_vec_computed = true;
  if(_debug){
    std::cerr << "done|" << std::endl;
  }
}

void PyramidCalculator::computePointsImage(
    Float3Image& points_image,
    const Float3Image& direction_vectors_image,
    const RawDepthImage& depth_image) {
  if(_debug){
    std::cerr << "|PyramidCalculator|computePointsImage|";
  }

  points_image.create(_rows, _cols);
  for (int r = 0; r < _rows; ++r) {
    cv::Vec3f* points_image_ptr = points_image.ptr<cv::Vec3f>(r);
    const cv::Vec3f* direction_ptr = direction_vectors_image.ptr<cv::Vec3f>(r);
    const unsigned short* depth_ptr = depth_image.ptr<unsigned short>(r);
    for (int c = 0; c < _cols;
         ++c, ++points_image_ptr, ++direction_ptr, ++depth_ptr) {
      // cv::Vec3f& image_pixel = *row_ptr;
      *points_image_ptr = (*direction_ptr) * (*depth_ptr);
    }
  }

  if(_debug){
    std::cerr << "done|" << std::endl;
  }
}

void PyramidCalculator::compute() {
  if (!_rgb_image || !_depth_image)
    throw std::runtime_error("brother, remember you are gonna die!");
  
  // convert RGB to grayscale
  cv::Mat gray_image;
  cv::cvtColor(*_rgb_image, gray_image, CV_RGB2GRAY);
  
  scaleCameraMatrixVector();

  // compute Points_Image, i.e. Float3Image containing for each pixel
  // a 3d vector with the 3d point coordinates
  Float3Image points_image;

  /// FOLLOWING OPTIMIZED WAYS SEEM TO BE NOT SUPPORTED IN OPENCV
  //  cv::multiply(_direction_vectors_image, *_depth_image, points_image);
  //  points_image = (*_depth_image).mul(_direction_vectors_image);
  computePointsImage(points_image, _direction_vectors_image, *_depth_image);
  
  // compute Normal Image, i.e. Float3Image containing the normals for every
  // pixel
  Float3Image normals_image;
  computeSimpleNormals(normals_image, points_image, 3, 3,
                       0.3);  // default values
  Float3Image smoothed_normals_image;
  normalBlur(smoothed_normals_image, normals_image, 3, 3);
  
  // iterate over _level_parameter_vector
  LevelParametersVector::iterator lp_it = _level_parameter_vector.begin();
  Float5ImageVector::iterator full_img_it = _full_image_vector.begin();
  Float5ImageVector::iterator full_img_der_r_it =
      _full_image_derivative_r_vector.begin();
  Float5ImageVector::iterator full_img_der_c_it =
      _full_image_derivative_c_vector.begin();
  CameraMatrixVector::iterator k_it = _K_vec.begin();

  for (lp_it; lp_it != _level_parameter_vector.end();
       ++lp_it, ++full_img_it, ++full_img_der_r_it, ++full_img_der_c_it,
       ++k_it) {
    const Eigen::Matrix3f& k = (*k_it);
    const float& fx = k(0, 0);
    const float& fy = k(1, 1);
    Float5Image& full_image = (*full_img_it);

    ///// TODO OPTIMIZE OPENCV SPLIT/MERGE OPERATIONS
    std::vector<cv::Mat> full_image_split;
    //split
    cv::split(full_image, full_image_split);

    if(_debug){
      std::cerr << "|PyramidCalculator|compute|fullImageSplit|done|" << std::endl;
    }

    //    std::cerr << "fullImage size:  " << full_image_split.size() << std::endl;
    
    // it uses BILINEAR INTERPOLATION by default
    // intensity
    std::cerr << "gray image size:     " << gray_image.size() << std::endl;
    std::cerr << "corresponding size:  " << full_image_split[0].size() << std::endl;
    
    cv::resize(gray_image, full_image_split[0], full_image_split[0].size(), fx,
               fy);

    if(_debug){
      std::cerr << "|PyramidCalculator|compute|grayResize|done|" << std::endl;
    }

    // depth
    //have a look at shrinkDepth method
    cv::resize(*_depth_image, full_image_split[1], full_image_split[1].size(),
               fx, fy);

    if(_debug){
      std::cerr << "|PyramidCalculator|compute|depthResize|done|" << std::endl;
    }

    // normals
    Float3Image resized_normals;
    cv::resize(smoothed_normals_image, resized_normals,
               full_image_split[1].size(), fx, fy);

    if(_debug){
      std::cerr << "|PyramidCalculator|compute|normalsResize|done|" << std::endl;
    }

    
    cv::Mat resized_normals_split[3];
    cv::split(resized_normals, resized_normals_split);
    full_image_split[2] = resized_normals_split[0];
    full_image_split[3] = resized_normals_split[1];
    full_image_split[4] = resized_normals_split[2];

    if(_debug){
      std::cerr << "|PyramidCalculator|compute|normalsSplit|done|" << std::endl;
    }


    std::cerr << "full_image channels: " << full_image.channels() << std::endl;

    std::cerr << "channel 0: " << full_image_split[0].depth() << std::endl;
    std::cerr << "channel 1: " << full_image_split[1].depth() << std::endl;
    std::cerr << "channel 2: " << full_image_split[2].depth() << std::endl;
    std::cerr << "channel 3: " << full_image_split[3].depth() << std::endl;
    std::cerr << "channel 4: " << full_image_split[4].depth() << std::endl;
    std::cerr << "FULL IMG depth: " << full_image.depth() << std::endl;

    cv::imshow("intensity", full_image_split[0]);
    cv::imshow("depth", full_image_split[1]*5);

    std::vector<cv::Mat> normals_splitted;
    normals_splitted.push_back(full_image_split[2]);
    normals_splitted.push_back(full_image_split[3]);
    normals_splitted.push_back(full_image_split[4]);
    cv::Mat normal_merge;
    cv::merge(normals_splitted, normal_merge);
    cv::imshow("normals", normal_merge);
    
    cv::waitKey(0);
    // // merge
    // cv::merge(full_image_split/*, full_image_split.size()*/, full_image);

    // if(_debug){
    //   std::cerr << "|PyramidCalculator|compute|merge|done|" << std::endl;
    // }

    
    // //compute Derivatives
    // // (u == r) (v == c)
    // cv::Sobel(full_image,(*full_img_der_r_it), CV_32F, 1, 0, 3, 1, 0,
    // 	      cv::BORDER_DEFAULT);
    // cv::Sobel(full_image,(*full_img_der_c_it), CV_32F, 0, 1, 3, 1, 0,
    // 	      cv::BORDER_DEFAULT);

    // if(_debug){
    //   std::cerr << "|PyramidCalculator|compute|Sobel|done|" << std::endl;
    // }

    
  }
}

}  // namespace srrg_projective_icp
