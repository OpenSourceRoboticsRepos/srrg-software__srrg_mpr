#include <Eigen/Cholesky>
#include <iostream>
#include <vector>

#include "pdp_solver.h"

namespace srrg_projective_icp {

PDPSolver::PDPSolver(const PDPProjector::ConstPtr projector)
    : _projector_ptr(projector) {
  _damping = 1.f;
}

void PDPSolver::setReferenceModel(const PDPProjector& projector,
                                  const Cloud& cloud) {
  BaseSolver::setReferenceModel(&cloud);
  projector.project(_ref_depth, _ref_indices, Eigen::Isometry3f::Identity(),
                    cloud);
  _ref_depth.setTo(0.0f, _ref_depth > 1e8f);
  computeCvImages(Target::REF, _ref_indices, cloud);
  cv::imshow("_ref_depth", _ref_depth * 10);
  cv::imshow("ref_gray_image", _ref_gray_image);
  computeRefSobels();
}

void PDPSolver::setCurrentModel(const PDPProjector& projector,
                                const Cloud& cloud,
                                const Eigen::Isometry3f& world_to_camera_pose) {
  BaseSolver::setCurrentModel(&cloud);
  _T = world_to_camera_pose;
  projector.project(_curr_depth, _curr_indices, world_to_camera_pose, cloud);
  _curr_depth.setTo(0.0f, _curr_depth > 1e8f);
  _camera_matrix = projector.K();

  computeCvImages(Target::CURR, _curr_indices, cloud);

  std::vector<cv::Mat> channels;
  channels.push_back(cv::Mat::zeros(_ref_depth.size(), _ref_depth.type()));
  channels.push_back(0.2f * _ref_depth);
  channels.push_back(0.2f * _curr_depth);
  cv::Mat colored_diff;
  cv::merge(channels, colored_diff);
  cv::imshow("color_diff", colored_diff);
}

void PDPSolver::computeRefSobels() {
  cv::Sobel(_ref_depth, _d_sobel_u, CV_32F, 1, 0, 3, 1, 0, cv::BORDER_DEFAULT);
  cv::Sobel(_ref_depth, _d_sobel_v, CV_32F, 0, 1, 3, 1, 0, cv::BORDER_DEFAULT);

  cv::imshow("_d_sobel_v", _d_sobel_v);
  cv::imshow("_d_sobel_u", _d_sobel_u);

  cv::Sobel(_ref_gray_image, _color_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(_ref_gray_image, _color_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  cv::imshow("_color_sobel_v", _color_sobel_v);
  cv::imshow("_color_sobel_u", _color_sobel_u);

  _normal_sobel_u.create(_ref_cv_normals.rows, _ref_cv_normals.cols);
  _normal_sobel_v.create(_ref_cv_normals.rows, _ref_cv_normals.cols);

  cv::Sobel(_ref_cv_normals, _normal_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(_ref_cv_normals, _normal_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  cv::imshow("_normal_sobel_u", _normal_sobel_u);
  cv::imshow("_normal_sobel_v", _normal_sobel_v);
}

void PDPSolver::computeCvImages(Target target, const IntImage& indices,
                                const Cloud& cloud) {
  cv::Mat* grey_image = nullptr;
  cv::Mat* normal_image = nullptr;
  switch (target) {
    case Target::CURR:
      grey_image = &_curr_gray_image;
      normal_image = &_curr_cv_normals;
      break;
    case Target::REF:
      grey_image = &_ref_gray_image;
      normal_image = &_ref_cv_normals;
      break;
  }
  int rows = indices.rows;
  int cols = indices.cols;
  *grey_image = cv::Mat::zeros(rows, cols, grey_image->type());
  *normal_image = cv::Mat::zeros(rows, cols, normal_image->type());
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      int idx = indices.at<int>(r, c);
      if (idx < 0) {
        continue;
      }
      grey_image->at<float>(r, c) = cloud[idx].rgb().norm();
      auto normal = cloud[idx].normal();
      cv::Vec3f& cv_normal = normal_image->at<cv::Vec3f>(r, c);
      cv_normal = cv::Vec3f(normal.x(), normal.y(), normal.z());
    }
  }

  auto blur_size = cv::Size(3, 3);
  cv::blur(*grey_image, *grey_image, blur_size);
  cv::blur(*grey_image, *grey_image, blur_size);
  cv::blur(*grey_image, *grey_image, blur_size);
}

bool PDPSolver::errorAndJacobian(Vector5f& error, Matrix5_6f& jacobian, int u,
                                 int v) {
  int idx = _curr_indices.at<int>(u, v);
  if (idx < 0) {
    return false;
  }
  float ref_color = _ref_gray_image.at<float>(u, v);
  float curr_color = _curr_gray_image.at<float>(u, v);

  /// normal error
  cv::Vec3f ref_cv_normal = _ref_cv_normals.at<cv::Vec3f>(u, v);
  cv::Vec3f curr_cv_normal = _curr_cv_normals.at<cv::Vec3f>(u, v);
  Eigen::Vector3f ref_normal =
      Eigen::Vector3f(ref_cv_normal[0], ref_cv_normal[1], ref_cv_normal[2]);
  Eigen::Vector3f curr_normal =
      Eigen::Vector3f(curr_cv_normal[0], curr_cv_normal[1], curr_cv_normal[2]);
  Eigen::Vector3f normal_error = curr_normal - ref_normal;

  error.head(3) = normal_error;
  /// depth error
  float depth_error = _curr_depth.at<float>(u, v) - _ref_depth.at<float>(u, v);
  if (fabs(depth_error) > 1e8f) {
    depth_error = 0.00f;
  }
  error(3) = depth_error;
  /// color error
  float intensity_error = curr_color - ref_color;
  error(4) = intensity_error;

  auto predicted_point = _T * _current->at(idx).point();
  auto predicted_normal = _T.linear() * curr_normal;

  /// ****** Computing Jone *****

  /// Full (Slower, but more readable) version
  // Jt (transformation)
  // Matrix7_6f Jt;
  // Jt.setZero();
  // Jt.block<3, 3>(0, 0).setIdentity();
  // Jt.block<3, 3>(0, 3) = skew(-predicted_point);
  // Jt.block<3, 3>(3, 3) = skew(-predicted_normal);
  // // Jt.block<1,3>(6,3) = zeros(3,1);

  // //    std::cerr << "Jt:\n" << Jt << std::endl;

  // projection
  Eigen::Vector3f phom = _camera_matrix * predicted_point;
  float iz = 1. / phom.z();
  float iz2 = iz * iz;

  // /// Jp (projection)
  // Matrix7f Jp;
  // Jp.setIdentity();
  // Jp.block<3, 3>(0, 0) << iz, 0, -phom.x() * iz2, 0, iz, -phom.y() * iz2, 0,
  // 0,
  //     1;

  // /// K (extended camera matrix)
  // Matrix7f K;
  // K.setIdentity();
  // K.block<3, 3>(0, 0) = _camera_matrix;

  // /// J one
  // Matrix7_6f Jone = Jp * K * Jt;

  // Faster way
  Eigen::Matrix3f Jprojection;
  Jprojection << iz, 0, -phom.x() * iz2, 0, iz, -phom.y() * iz2, 0, 0, 1;
  Eigen::Matrix3f JpK = Jprojection * _camera_matrix;

  Matrix7_6f Jone;
  Jone.setZero();

  Jone.block<3, 3>(0, 0) = JpK;
  Jone.block<3, 3>(0, 3) = JpK * skew(-predicted_point);
  Jone.block<3, 3>(3, 3) = skew(-predicted_normal);

  /// retrieve sobel terms for J_img
  cv::Vec3f cv_normal_sobel_u = _normal_sobel_u.at<cv::Vec3f>(u, v);
  Eigen::Vector3f normal_sobel_u(cv_normal_sobel_u[0], cv_normal_sobel_u[1],
                                 cv_normal_sobel_u[2]);
  cv::Vec3f cv_normal_sobel_v = _normal_sobel_v.at<cv::Vec3f>(u, v);
  Eigen::Vector3f normal_sobel_v(cv_normal_sobel_v[0], cv_normal_sobel_v[1],
                                 cv_normal_sobel_v[2]);
  float d_sobel_u = _d_sobel_u.at<float>(u, v);
  float d_sobel_v = _d_sobel_v.at<float>(u, v);
  float color_sobel_u = _color_sobel_u.at<float>(u, v);
  float color_sobel_v = _color_sobel_v.at<float>(u, v);

  if (cv_normal_sobel_u != cv_normal_sobel_u ||
      cv_normal_sobel_v != cv_normal_sobel_v || d_sobel_u != d_sobel_u ||
      d_sobel_v != d_sobel_v || color_sobel_u != color_sobel_u ||
      color_sobel_v != color_sobel_v)
    return false;

  /// J_IMG
  Matrix5_7f J_img;
  J_img.setZero();

  /// Normal Part of J_IMG
  // den/du
  J_img.block<3, 1>(0, 0) = -normal_sobel_u;
  // den/dv
  J_img.block<3, 1>(0, 1) = -normal_sobel_v;
  // den/dd
  // J_img.block<3,1>(0,2) = Eigen::Vector3f::Zero();
  // den/di
  // J_img.block<3,1>(0,3) = Eigen::Vector3f::Zero();
  // den/dn
  J_img.block<3, 3>(0, 4) = Eigen::Matrix3f::Identity();

  /// Depth Part of J_IMG
  // ded/du
  J_img(3, 0) = -d_sobel_u;
  // ded/dv
  J_img(3, 1) = -d_sobel_v;
  // ded/dd
  J_img(3, 2) = 1;
  // ded/di
  // J_img(3,2) = 0;
  // ded/dn
  // J_img.block<1,3>(3,3) = Eigen::Vector3f::Zero();

  /// Intensity Part of J_IMG
  // dei/du
  J_img(4, 0) = -color_sobel_u;
  // dei/dv
  J_img(4, 1) = -color_sobel_v;
  // dei/dd
  // J_img(4,2) = 0;
  // dei/di
  J_img(4, 2) = 1;
  // dei/dn
  // J_img.block<1,3>(4,3) = Eigen::Vector3f::Zero();

  // std::cerr << "Jimg:\n" << J_img << std::endl;

  jacobian = J_img * Jone;
  return true;
}

void PDPSolver::linearize() {
  _H.setZero();
  _b.setZero();
  _num_inliers = 0;
  _chi_inliers = 0;
  _chi_outliers = 0;
  Matrix5f omega;
  omega.setIdentity();
  // omega *= 100;  // normal part
  // omega(3, 3) = 1000;  // depth part
  // omega(4, 4) = 1000;

  for (int r = 0; r < _ref_depth.rows; ++r) {
    for (int c = 0; c < _ref_depth.cols; ++c) {
      Vector5f e;
      e.setZero();
      Matrix5_6f J;
      J.setZero();
      if (!errorAndJacobian(e, J, r, c)) {
        continue;
      }
      float chi = e.dot(e);
      _chi_inliers += chi;
      float lambda = 1;
      _H += J.transpose() * omega * J * lambda;
      _b += J.transpose() * omega * e * lambda;
    }
  }
}

void PDPSolver::oneRound() {
  using namespace std;
  linearize();
  _H += Matrix6f::Identity() * _damping;

  cerr << " chi_inliers: \t\t\t\t\t" << _chi_inliers;
  //    cerr << "\n num_inliers: " << _num_inliers;
  cerr << endl;

  cerr << "H:\n" << _H << endl;
  cerr << "b: " << _b.transpose() << endl;
  // compute a solution
  Vector6f dx = _H.ldlt().solve(-_b);
  // return v2tEuler(dx);
  _T = v2tEuler(dx) * _T;  // <--- CHECK THIS

  // ensure that the computed linear part of _T
  // is a rotation matrix
  Eigen::Matrix3f R = _T.linear();
  Eigen::Matrix3f E = R.transpose() * R;
  E.diagonal().array() -= 1;
  _T.linear() -= 0.5 * R * E;
}
}
