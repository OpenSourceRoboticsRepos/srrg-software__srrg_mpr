#include "minimal_solver.h"
#include "pdp_defs.h"
#include <omp.h>

using namespace std;  // evaffangulo

//#define _GO_PARALLEL_
namespace srrg_projective_icp {

// uncomment this  to enable the nan check
// #define __NAN_CHECK__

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

void MinimalSolver::linearize(Matrix6f& H,
                              Vector6f& b,
                              size_t min_index,
                              size_t max_index) {
  H.setZero();
  b.setZero();
  Matrix5f omega;
  omega.setIdentity();
  omega(0, 0) = 1;               // intensity
  omega(1, 1) = 1;               // depth
  omega.block<3, 3>(2, 2) *= 1;  // normal
  int error = 0;
  const float max_error = 0.5;
  float lambda = 1;
  Vector5f e;
  Matrix5_6f J;
  int num_inliers = 0;
  for (size_t i = min_index; i < max_index; ++i) {
    e.setZero();
    J.setZero();
    if (!errorAndJacobian(e, J, _cloud[i])) { continue; }
    //  e(0) = 0;
    float chi = e.dot(e);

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
    }
    error += chi;
    H.noalias() += J.transpose() * omega *  J * lambda;
    b.noalias() += J.transpose() * omega *  e * lambda;
  }
  std::cerr << "chi2:\t" << error << "\t num_inliers: " << num_inliers
	    << "\t_cloud_size: " << _cloud.size() <<  std::endl;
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
  //assuming that the order is RGB
  return R2YF*rgb(0) + G2YF*rgb(1) + R2YF*rgb(2);
}

bool MinimalSolver::errorAndJacobian(Vector5f& error,
                                     Matrix5_6f& jacobian,
                                     const RichPoint3D& full_point) {
  using namespace std;
  // remap the point
  const float intensity = pointRgb2Gray(full_point.rgb());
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

  int irow = cvRound(row);
  int icol = cvRound(col);

  if (irow >= _rows || icol >= _cols) return false;

  // fetch the image measurement and derivatives
  const Vec5f& cv_measurement = _full_image.at<Vec5f>(irow, icol);
  const Vec5f& dx = _derivative_rows.at<Vec5f>(irow, icol);
  const Vec5f& dy = _derivative_cols.at<Vec5f>(irow, icol);
  Eigen::Map<const Vector5f> measurement(&cv_measurement[0]);
  error = -measurement;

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

  if (image_derivatives.row(1).squaredNorm()>0.04) {
    return false;
  }
  

  if (image_derivatives.row(0).squaredNorm()<0.3)
    return false;

  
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
  J_proj(1, 1) = J_proj(1, 4) = fy * iz;
  J_proj(0, 2) = J_proj(0, 5) = cx * iz - camera_point.x() * iz2;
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

  error[0] += intensity;
  error[1] += z;
  error[2] += predicted_normal[0];
  error[3] += predicted_normal[1];
  error[4] += predicted_normal[2];

  // chain rule to get the jacobian
  jacobian = image_derivatives * J_proj;

  // massage the jacobian by subtracting the derivatives of the projected
  // quantities
  jacobian.block<1, 3>(1, 3) += J_pose_R.row(2);
  jacobian(1, 2) += 1;

  // J_normal/dPert -= -skew(predicted normal)
  jacobian.block<3, 3>(2, 3) += skew(-predicted_normal);

  return true;
}

bool MinimalSolver::errorAndJacobianOld(Vector5f& error,
                                        Matrix5_6f& jacobian,
                                        const RichPoint3D& full_point) {

  using namespace std;
  // remap the point
  const float intensity = pointRgb2Gray(full_point.rgb());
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

  int irow = cvRound(row);
  int icol = cvRound(col);

  if (irow >= _rows || icol >= _cols) return false;

  //---------------------------------------------
  
  // int idx = _moving_indices.at<int>(u, v);
  // int static_idx = _static_indices.at<int>(u, v);
  // if (idx < 0 || static_idx < 0) { return false; }
  const Vec5f& cv_measurement = _full_image.at<Vec5f>(irow, icol);
  Eigen::Map<const Vector5f> measurement(&cv_measurement[0]);
 

  /// ****** Computing errors *****
  /// depth error
  float depth_error = z - measurement(1);
  if (fabs(depth_error) > 1e8f) { depth_error = 0.00f; }
  error(0) = depth_error;

  /// color error
  error(1) = intensity - measurement(0);

  /// normal error
  Eigen::Vector3f normal_error = predicted_normal - measurement.block<3,1>(2,0);
  error.tail(3) = normal_error;

  const Eigen::Vector3f& predicted_point = robot_point;

  /// ****** Computing Jone *****

  // projection
  float iz2 = iz * iz;

  // Faster way
  Eigen::Matrix3f Jprojection;
  Jprojection << iz, 0, -camera_point.x() * iz2, 0, iz, -camera_point.y() * iz2, 0, 0, 1;
  Eigen::Matrix3f JpK = Jprojection * _camera_matrix;

  Matrix7_6f Jone;
  Jone.setZero();

  Jone.block<3, 3>(0, 0) = JpK;
  Jone.block<3, 3>(0, 3) = JpK * skew(-predicted_point);
  Jone.block<3, 3>(3, 3) = skew(-predicted_normal);

  /// ****** Computing Jimg *****

  const Vec5f& dx = _derivative_rows.at<Vec5f>(irow, icol);
  Eigen::Map<const Vector5f> dx_eig(&dx[0]);

  const Vec5f& dy = _derivative_cols.at<Vec5f>(irow, icol);
  Eigen::Map<const Vector5f> dy_eig(&dy[0]);
  
  Eigen::Matrix<float, 5, 2> J_img;
  J_img.setZero();
  J_img(0, 0) = -dx_eig(1);
  J_img(1, 0) = -dx_eig(0);
  J_img.block<3, 1>(2, 0) = -dx_eig.block<3,1>(2,0);
  J_img(0, 1) = -dy_eig(1);
  J_img(1, 1) = -dy_eig(0);
  J_img.block<3, 1>(2, 1) = -dy_eig.block<3,1>(2,0);

  /// ****** Computing jacobian *****

  jacobian = J_img * Jone.block<2, 6>(0, 0);
  jacobian += Jone.block<5, 6>(2, 0);

  return true;
}
}
