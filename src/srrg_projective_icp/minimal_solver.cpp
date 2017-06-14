#include "minimal_solver.h"
#include "pdp_defs.h"
#include <omp.h>

using namespace std;  // evaffangulo

//#define _GO_PARALLEL_
namespace srrg_projective_icp {

// uncomment this  to enable the nan check
// #define __NAN_CHECK__

// uncomment to populate and visualize error_image
//#define __B_TEST__

MinimalSolver::MinimalSolver() {
  _T = Eigen::Isometry3f::Identity();
  _camera_matrix = Eigen::Matrix3f::Identity();
  _H = Matrix6f::Identity();
  _b = Vector6f::Zero();
  _rows = 0;
  _cols = 0;
  _max_depth = 0.f;  // usually taken from projector->MaxDistance()
  _min_depth = 0.f;
  _damping = 0.f;
  _verbose = false;
  _generate_error_image = false;
  _mask_images_set = false;
  _omega_intensity = 1.f;
  _omega_depth = 1.f;
  _omega_normal = 1.f;
}

/*
  According to openCV documentation, these constant are used to
  perform rgb2gray conversion, see
  https://github.com/opencv/opencv/blob/master/modules/imgproc/src/color.cpp#L109
*/
const float B2YF = 0.114f;
const float G2YF = 0.587f;
const float R2YF = 0.299f;
// for the formula used, see
// http://docs.opencv.org/2.4/modules/imgproc/doc/miscellaneous_transformations.html#void%20cvtColor%28InputArray%20src,%20OutputArray%20dst,%20int%20code,%20int%20dstCn%29
float pointRgb2Gray(const Eigen::Vector3f& rgb) {
  // assuming that the order is RGB
  return R2YF * rgb(0) + G2YF * rgb(1) + R2YF * rgb(2);
}

  // a frocioPoint is a Good Point!
bool MinimalSolver::frocioPoint(const int row, const int col, const int range) {
  const int rowB = row - range;
  const int colB = col - range;

  if(rowB < 0 || colB < 0)
    return false;
  
  const int rowD = rowB;
  const int colD = col + range;
  
  const int rowC = row + range;
  const int colC = colB;
  
  const int rowA = rowC;
  const int colA = colD;

  const int integral_valueA = _mask_integral_image.at<int>(rowA, colA);
  const int integral_valueB = _mask_integral_image.at<int>(rowB, colB);
  const int integral_valueC = _mask_integral_image.at<int>(rowC, colC);
  const int integral_valueD = _mask_integral_image.at<int>(rowD, colD);

  if(integral_valueA - integral_valueD - integral_valueC + integral_valueB > 0)
    return false;

  return true;
}

template <typename T>
bool getSubpixel(T& value,
                 const cv::Mat& img,
                 const Eigen::Vector2f& image_point) {
  if (image_point.x() < 0) return false;

  if (image_point.y() < 0) return false;

  int x0 = image_point.x();
  int x1 = x0 + 1;

  if (x1 >= img.cols) return false;

  int y0 = image_point.y();
  int y1 = y0 + 1;
  if (y1 >= img.rows) return false;

  float dx = image_point.x() - (float)x0;
  float dy = image_point.y() - (float)y0;

  // if (_mask.at<unsigned char>(x0,y0))
  //   return false;
  // if (_mask.at<unsigned char>(x0,y1))
  //   return false;
  // if (_mask.at<unsigned char>(x1,y0))
  //   return false;
  // if (_mask.at<unsigned char>(x1,y1))
  //   return false;

  const T& v00 = img.at<T>(y0, x0);
  const T& v01 = img.at<T>(y0, x1);
  const T& v10 = img.at<T>(y1, x0);
  const T& v11 = img.at<T>(y1, x1);

  value = (v00 * (1.f - dx) + v01 * dx) * (1.f - dy) +
          (v10 * (1.f - dx) + v11 * dx) * dy;
  return true;
}

bool MinimalSolver::errorAndJacobian(int& irow,
                                     int& icol,
                                     Vector5f& error,
                                     Matrix5_6f& jacobian,
                                     const RichPoint3D& full_point) {
  using namespace std;

  irow = 0;
  icol = 0;

  // remap the point
  const float intensity =
      full_point.rgb().x(); /*pointRgb2Gray(full_point.rgb());*/
  const Eigen::Vector3f robot_point = _T * full_point.point();
  const Eigen::Vector3f predicted_normal = _T.linear() * full_point.normal();

  // if behind or too far, do nothing
  const float z = robot_point.z();
  if (z < _min_depth || z > _max_depth) return false;

  // project the point
  const float iz = 1.0f / z;
  const Eigen::Vector3f camera_point = _camera_matrix * robot_point;
  const Eigen::Vector2f image_point(camera_point.x() * iz,
                                    camera_point.y() * iz);
  const float& row = image_point.y();
  const float& col = image_point.x();
  if (row < 0 || col < 0) return false;

  irow = cvRound(row);
  icol = cvRound(col);

  if (irow >= _rows || icol >= _cols) return false;

  if(_mask_images_set && !frocioPoint(irow, icol))
    return false;
  
  Vec5f cv_measurement;
  Vec5f dx;
  Vec5f dy;

  bool ok = getSubpixel(cv_measurement, _full_image, image_point);
  if (!ok) return false;

  getSubpixel(dx, _derivative_rows, image_point);
  getSubpixel(dy, _derivative_cols, image_point);
  if (cv_measurement[1] < _min_depth) return false;

  /*
  // fetch the image measurement and derivatives
  const Vec5f& cv_measurement = _full_image.at<Vec5f>(irow, icol);
  if (cv_measurement[1] < _min_depth) return false;
  const Vec5f& dx = _derivative_rows.at<Vec5f>(irow, icol);
  const Vec5f& dy = _derivative_cols.at<Vec5f>(irow, icol);
  */

  Eigen::Map<const Vector5f> measurement(&cv_measurement[0]);
  error = -measurement;

  error[0] += intensity;
  error[1] += z;
  error[2] += predicted_normal[0];
  error[3] += predicted_normal[1];
  error[4] += predicted_normal[2];

  // measurement << cv_measurement[0], cv_measurement[1], cv_measurement[2],
  //     cv_measurement[3], cv_measurement[4];
  Matrix5_2f image_derivatives;  // with the '-' sign already
                                 // clang-format off
    image_derivatives <<
      -dx[0], -dy[0],
      -dx[1], -dy[1],
      -dx[2], -dy[2],
      -dx[3], -dy[3],
      -dx[4], -dy[4];
                                 // clang-format on

  if (image_derivatives.row(1).squaredNorm() > 0.1) {  // depth
    return false;
  }

  const float depth_error_threshold = 0.25;
  if (std::pow(error(1), 2) > depth_error_threshold) {  // depth
    return false;
  }

  /*
  const float normal_error_threshold = 1;
  if (error.block<3,1>(2,0).squaredNorm() > normal_error_threshold)
    return false;
  */

  bool clear_normal_component = false;
  const float nden = image_derivatives.block<3, 2>(2, 0).squaredNorm();
  float ndet = 0.01;
  if (nden > ndet) { image_derivatives.block<3, 2>(2, 0) *= sqrt(ndet / nden); }

// 08/06 giorgio
// image_derivatives.block<3,2>(2,0).setZero();

//   if (image_derivatives.row(0).squaredNorm()<0.3){ //intensity
// #ifdef __B_TEST__
//   _error_image.at<float>(irow, icol) = 0.5;
// #endif //__B_TEST__
//     return false;
//   }

#ifdef __NAN_CHECK__

  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 2; ++j) {
      if (std::isnan(image_derivatives(i, j))) {
        std::cerr << "\nimage derivative " << i + 1 << " " << j + 1 << "\n"
                  << image_derivatives << std::endl;
        throw std::runtime_error("Naaaananana");
      }
    }
  }
#endif  // __NAN_CHECK__

  // compute the rotational part of the pose jacobian, the translation is the
  // identity
  const Eigen::Matrix3f J_pose_R = skew(-robot_point);

  // extract values from hom for readability
  const float iz2 = iz * iz;

  // enable this when confident
  // extract the valiues from camera matrix
  const float& fx = _camera_matrix(0, 0);
  const float& fy = _camera_matrix(1, 1);
  const float& cx = _camera_matrix(0, 2);
  const float& cy = _camera_matrix(1, 2);

  // computes J_hom*K explicitly to avoid matrix multiplication
  // and stores it in the right part of J_proj
  Matrix2_6f J_proj;
  J_proj.setZero();
  // fill the left  and the right 2x3 blocks of J_proj with J_hom*K
  J_proj(0, 0) = J_proj(0, 3) = fx * iz;
  J_proj(0, 2) = J_proj(0, 5) = cx * iz - camera_point.x() * iz2;
  J_proj(1, 1) = J_proj(1, 4) = fy * iz;
  J_proj(1, 2) = J_proj(1, 5) = cy * iz - camera_point.y() * iz2;

  // multiply the right 2x3 block of J_proj= J_hom*K*J_pose_R;
  J_proj.block<2, 3>(0, 3) *= J_pose_R;

  // subtract the projected value from fetched value to get error
  // cerr << "reference" << error.transpose() << endl;

  // Vector5f prediction;
  // prediction[0] = intensity;
  // prediction[1] = z;
  // prediction[2] = predicted_normal[0];
  // prediction[3] = predicted_normal[1];
  // prediction[4] = predicted_normal[2];

  // chain rule to get the jacobian
  jacobian = image_derivatives * J_proj;

  // massage the jacobian by subtracting the derivatives of the projected
  // quantities
  jacobian.block<1, 3>(1, 3) += J_pose_R.row(2);
  jacobian(1, 2) += 1;

  // J_normal/dPert -= -skew(predicted normal)
  jacobian.block<3, 3>(2, 3) += skew(-predicted_normal);

  // if (clear_normal_component){
  //   jacobian.block<3,6>(2,0).setZero();
  //   error.block<3,1>(2,0).setZero();
  // }

  return true;
}

void MinimalSolver::linearize(Matrix6f& H,
                              Vector6f& b,
                              size_t min_index,
                              size_t max_index) {
  if (_generate_error_image) {
    _channel_error_image.create(_rows, _cols);
    _channel_error_image = 0.f;
  }

#ifdef __B_TEST__
  _error_image.create(_rows, _cols);
  _error_image = 0.f;
  FloatImage norm_image;
  norm_image.create(_rows, _cols);
#endif  //__B_TEST__

  H.setZero();
  b.setZero();
  Matrix5f omega;
  omega.setIdentity();
  omega(0, 0) = _omega_intensity;            // intensity
  omega(1, 1) = _omega_depth;                // depth
  omega.block<3, 3>(2, 2) *= _omega_normal;  // normal
  int error = 0;
  const float max_error = .01;
  float lambda = 1;
  Vector5f e;
  Matrix5_6f J;
  int num_inliers = 0;
  int irow = 0, icol = 0;
  srrg_core::Vec5f vec5one = 1.f;
  for (size_t i = min_index; i < max_index; ++i) {
    e.setZero();
    J.setZero();
    if (!errorAndJacobian(irow, icol, e, J, _cloud[i])) {
#ifdef __B_TEST__
      _error_image.at<float>(irow, icol) = 1.0;
#endif
      if (_generate_error_image) {
        _channel_error_image.at<srrg_core::Vec5f>(irow, icol) = vec5one;
      }

      continue;
    }
    //  e(0) = 0;
    float chi = e.transpose() * omega * e;
#ifdef __B_TEST__
    _error_image.at<float>(irow, icol) = 0.5;
#endif
    if (_generate_error_image) {
      _channel_error_image.at<srrg_core::Vec5f>(irow, icol) =
          srrg_core::Vec5f(e(0), e(1), e(2), e(3), e(4));
    }

#ifdef __NAN_CHECK__
    for (size_t l = 0; l < 5; ++l) {
      if (std::isnan(e(l))) {
        std::cerr << std::endl << e.transpose() << std::endl;
        throw std::runtime_error("BATMAAAAANAnAnA");
      }
    }

    for (int r = 0; r < 5; ++r)
      for (int c = 0; c < 6; ++c) {
        if (std::isnan(J(r, c))) {
          std::cerr << std::endl << J << std::endl;
          throw std::runtime_error("BATMAAAAANAnAnA");
        }
      }
#endif  // __NAN_CHECK__

    if (chi > max_error) {
      lambda = sqrt(max_error / chi);
    } else {
      num_inliers++;
#ifdef __B_TEST__
      _error_image.at<float>(irow, icol) = chi;
#endif
    }
    error += chi;
    H.noalias() += J.transpose() * omega * J * lambda;
    b.noalias() += J.transpose() * omega * e * lambda;
  }
  if (_verbose) {
    std::cerr << "chi2:\t" << error << "\t num_inliers: " << num_inliers
              << "\t_cloud_size: " << _cloud.size() << std::endl;
  }
#ifdef __B_TEST__
  std::vector<cv::Mat> full_to_split, normal_to_split(3);
  cv::split(_full_image, full_to_split);
  normal_to_split[0] = full_to_split[2];
  normal_to_split[1] = full_to_split[3];
  normal_to_split[2] = full_to_split[4];
  Float3Image reference_normals;
  cv::merge(normal_to_split, reference_normals);
  cv::imshow("image normals", reference_normals);

  cv::imshow("error image", _error_image);

  std::vector<cv::Mat> splitted_channels_error_image;
  cv::split(_channel_error_image, splitted_channels_error_image);
  cv::imshow("intensity error", splitted_channels_error_image[0]);
  cv::imshow("depth error", splitted_channels_error_image[1] * 10);

  Float3Image channel_normal_error;
  std::vector<cv::Mat> remerged_normals(3);
  remerged_normals[0] = splitted_channels_error_image[2];
  remerged_normals[1] = splitted_channels_error_image[3];
  remerged_normals[2] = splitted_channels_error_image[4];
  cv::merge(remerged_normals, channel_normal_error);
  cv::imshow("normal error", channel_normal_error);

  cv::waitKey(0);
#endif  //__B_TEST__
}

void MinimalSolver::linearize() {
  _H.setZero();
  _b.setZero();
  size_t num_points = _cloud.size();
#ifdef _GO_PARALLEL_
  int this_num_threads = omp_get_max_threads();
  int points_per_thread = num_points / this_num_threads;
  Matrix6f tH[this_num_threads];
  Vector6f tb[this_num_threads];

#pragma omp parallel num_threads(this_num_threads)
  {
    int thread_id = omp_get_thread_num();
    int imin = points_per_thread * thread_id;
    int imax = imin + points_per_thread;
    linearize(tH[thread_id], tb[thread_id], imin, imax);
  }

  for (int thread_id = 0; thread_id < this_num_threads; thread_id++) {
    _H.noalias() += tH[thread_id];
    _b.noalias() += tb[thread_id];
  }

#else  // _GO_PARALLEL_
  linearize(_H, _b, 0, num_points);

#endif  // _GO_PARALLEL_
}

void MinimalSolver::compute() {
  if (_rows == 0 || _cols == 0)
    throw std::runtime_error("You forgot to setup image!");
  if (_rows != _derivative_rows.rows || _cols != _derivative_rows.cols)
    throw std::runtime_error(
        "Mismatch between image size and derivative(rows) image size!");
  if (_rows != _derivative_cols.rows || _cols != _derivative_cols.cols)
    throw std::runtime_error(
        "Mismatch between image size and derivative(cols) image size!");
  if (_camera_matrix == Eigen::Matrix3f::Identity())
    throw std::runtime_error("You forgot to setup camera matrix!");
  if (_max_depth == 0.f || _min_depth == 0.f)
    throw std::runtime_error("You forgot to setup min&max depth!");
  if (_damping == 0.f)
    std::cerr
        << "You leave the damping to 0.f by default\nMay the force be with you";

  linearize();
  _H += Matrix6f::Identity() * _damping;

  // std::cerr << std::endl << _H << std::endl;
  // std::cerr << std::endl << _b.transpose() << std::endl;

  // compute a solution
  Vector6f dx = _H.ldlt().solve(-_b);

  _T = v2tEuler(dx) * _T;

  // ensure that the computed linear part of _T
  // is a rotation matrix
  Eigen::Matrix3f R = _T.linear();
  Eigen::Matrix3f E = R.transpose() * R;
  E.diagonal().array() -= 1;
  _T.linear() -= 0.5 * R * E;
}
}
