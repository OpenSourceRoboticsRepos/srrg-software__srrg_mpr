#include "minimal_solver.h"
#include "pdp_defs.h"

namespace srrg_projective_icp {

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

  const T& v00 = img.at<T>(y0, x0);
  const T& v01 = img.at<T>(y0, x1);
  const T& v10 = img.at<T>(y1, x0);
  const T& v11 = img.at<T>(y1, x1);

  value = (v00 * (1.f - dx) + v01 * dx) * (1.f - dy) +
          (v10 * (1.f - dx) + v11 * dx) * dy;
  return true;
}

SimplePoint MinimalSolver::getPredictedPoint(const RichPoint3D& pt) const {
  // TODO(igor): for now we just use a single channel of the image, because we
  // expect it to have all the same values inside. To be fixed later.
  return SimplePoint{_T * pt.point(), _T.linear() * pt.normal(), pt.rgb().x()};
}

bool MinimalSolver::errorAndJacobian(int& irow,
                                     int& icol,
                                     Vector5f& error,
                                     Matrix5_6f& jacobian,
                                     const SimplePoint& predicted_point) {
  irow = 0;
  icol = 0;

  // remap the point
  const float intensity = predicted_point.intensity();
  const Eigen::Vector3f& robot_point = predicted_point.point();
  const Eigen::Vector3f predicted_normal = predicted_point.normal();

  // if behind or too far, do nothing
  const float z = robot_point.z();
  if (z < _min_depth || z > _max_depth) { return false; }

  // project the point
  const float iz = 1.0f / z;
  const Eigen::Vector3f camera_point = _camera_matrix * robot_point;
  const Eigen::Vector2f image_point(camera_point.x() * iz,
                                    camera_point.y() * iz);
  const float& row = image_point.y();
  const float& col = image_point.x();
  if (row < 0 || col < 0) { return false; }

  irow = cvRound(row);
  icol = cvRound(col);

  if (irow >= _rows || icol >= _cols) { return false; }

  Vec5f cv_measurement;
  Vec5f dx;
  Vec5f dy;

  bool ok = getSubpixel(cv_measurement, _full_image, image_point);
  if (!ok) { return false; }

  getSubpixel(dx, _derivative_rows, image_point);
  getSubpixel(dy, _derivative_cols, image_point);
  if (cv_measurement[1] < _min_depth) return false;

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

  const float nden = image_derivatives.block<3, 2>(2, 0).squaredNorm();
  float ndet = 0.01;
  if (nden > ndet) { image_derivatives.block<3, 2>(2, 0) *= sqrt(ndet / nden); }

  // compute the rotational part of the pose jacobian, the translation is the
  // identity
  const Eigen::Matrix3f J_pose_R = skew(-robot_point);

  // enable this when confident
  // extract the valiues from camera matrix
  float fx = _camera_matrix(0, 0);
  float fy = _camera_matrix(1, 1);
  float cx = _camera_matrix(0, 2);
  float cy = _camera_matrix(1, 2);

  // computes J_hom*K explicitly to avoid matrix multiplication
  // and stores it in the right part of J_proj
  Matrix2_6f J_proj;
  J_proj.setZero();
  // fill the left  and the right 2x3 blocks of J_proj with J_hom*K
  J_proj(0, 0) = J_proj(0, 3) = fx * iz;
  J_proj(0, 2) = J_proj(0, 5) = cx * iz - image_point.x() * iz;
  J_proj(1, 1) = J_proj(1, 4) = fy * iz;
  J_proj(1, 2) = J_proj(1, 5) = cy * iz - image_point.y() * iz;

  // multiply the right 2x3 block of J_proj= J_hom*K*J_pose_R;
  J_proj.block<2, 3>(0, 3) *= J_pose_R;

  // chain rule to get the jacobian
  jacobian = image_derivatives * J_proj;

  // massage the jacobian by subtracting the derivatives of the projected
  // quantities
  jacobian.block<1, 3>(1, 3) += J_pose_R.row(2);
  jacobian(1, 2) += 1;

  jacobian.block<3, 3>(2, 3) += skew(-predicted_normal);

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
  srrg_core::Vec5f vec5one = 0.f;
  for (size_t i = min_index; i < max_index; ++i) {
    SimplePoint predicted_point = getPredictedPoint(_cloud[i]);
    ImagePoint2f image_point_f =
        ImagePoint2f::Project(_camera_matrix, predicted_point.point());
    if (image_point_f.row() < 0 ||
        image_point_f.row() >= _channel_error_image.rows ||
        image_point_f.col() < 0 ||
        image_point_f.col() >= _channel_error_image.cols) {
      continue;
    }
    ImagePoint2i image_point(image_point_f.row(), image_point_f.col());

    e.setZero();
    J.setZero();
    if (!errorAndJacobian(irow, icol, e, J, predicted_point)) {
      if (_generate_error_image) {
        _channel_error_image.at<srrg_core::Vec5f>(image_point.row(),
                                                  image_point.col()) = vec5one;
      }

      continue;
    }
    //  e(0) = 0;
    float chi = e.transpose() * omega * e;
    if (_generate_error_image) {
      _channel_error_image.at<srrg_core::Vec5f>(image_point.row(),
                                                image_point.col()) =
          srrg_core::Vec5f(e(0), e(1), e(2), e(3), e(4));
    }

    if (chi > max_error) {
      lambda = sqrt(max_error / chi);
    } else {
      num_inliers++;
    }
    error += chi;
    H.noalias() += J.transpose() * omega * J * lambda;
    b.noalias() += J.transpose() * omega * e * lambda;
  }
  if (_verbose) {
    std::cerr << "chi2:\t" << error << "\t num_inliers: " << num_inliers
              << "\t_cloud_size: " << _cloud.size() << std::endl;
  }
}

void MinimalSolver::linearize() {
  _H.setZero();
  _b.setZero();
  size_t num_points = _cloud.size();
  linearize(_H, _b, 0, num_points);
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
