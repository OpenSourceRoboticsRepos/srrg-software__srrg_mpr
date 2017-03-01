#include <Eigen/Cholesky>
#include <iostream>

#include "pdp_solver.h"

namespace srrg_projective_icp {

void PDPSolver::init(const FloatImage& ref_depth,
                     const Float3Image& ref_cv_normals,
                     const FloatImage& ref_gray_image) {
  _ref_depth = ref_depth;
  _ref_gray_image = ref_gray_image;
  _ref_cv_normals = ref_cv_normals;
  computeRefSobels();
}

void PDPSolver::updateCurrent(const PDPProjector& projector, const Cloud& cloud,
                              const Eigen::Isometry3f& world_to_camera_pose) {
  _curr_cloud = &cloud;
  _world_to_camera_pose = world_to_camera_pose;
  projector.project(_curr_depth, _curr_indices, world_to_camera_pose, cloud);
  _camera_matrix = projector.K();
}

void PDPSolver::init(const Camera& camera_, const Vector4fVector& world_points,
                     const Vector3fVector& world_points_normals,
                     const Vector4fVector& reference_image_points,
                     const FloatImage& reference_depth_image,
                     const FloatImage& reference_color_image,
                     const Float3Image& reference_depth_image_normals) {
  _camera = camera_;
  _world_points = &world_points;
  _world_points_normals = &world_points_normals;
  _reference_image_points = &reference_image_points;
  _reference_depth_image = &reference_depth_image;
  _reference_color_image = &reference_color_image;
  _reference_depth_image_normals = &reference_depth_image_normals;

  if (!_sobels_computed) {
    computeSobels();
    _sobels_computed = true;
  }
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

void PDPSolver::computeSobels() {
  // compute sobel on d_image
  cv::Sobel(*_reference_depth_image, _d_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  /// Gradient Y
  cv::Sobel(*_reference_depth_image, _d_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  cv::imshow("_d_sobel_v", _d_sobel_v);
  cv::imshow("_d_sobel_u", _d_sobel_u);

  // compute sobel on color_image
  cv::Sobel(*_reference_color_image, _color_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  /// Gradient Y
  cv::Sobel(*_reference_color_image, _color_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  cv::imshow("_color_sobel_v", _color_sobel_v);
  cv::imshow("_color_sobel_u", _color_sobel_u);

  _normal_sobel_u.create((*_reference_depth_image_normals).rows,
                         (*_reference_depth_image_normals).cols);
  _normal_sobel_v.create((*_reference_depth_image_normals).rows,
                         (*_reference_depth_image_normals).cols);

  cv::Sobel(*_reference_depth_image_normals, _normal_sobel_u, CV_32F, 1, 0, 3,
            1, 0, cv::BORDER_DEFAULT);
  // Gradient Y
  cv::Sobel(*_reference_depth_image_normals, _normal_sobel_v, CV_32F, 0, 1, 3,
            1, 0, cv::BORDER_DEFAULT);

  cv::imshow("_normal_sobel_u", _normal_sobel_u);
  cv::imshow("_normal_sobel_v", _normal_sobel_v);
}

bool PDPSolver::errorAndJacobian(Vector5f& error, Matrix5_6f& jacobian, int u,
                                 int v) {
  int idx = _curr_indices.at<int>(u, v);

  float f_image_uv = 1;  // _f_image.at<float>(u,v);
  float ref_color = _reference_color_image->at<float>(u, v);
  float curr_color = _curr_cloud->at(idx).rgb().norm();

  /// normal error
  auto curr_normal = _curr_cloud->at(idx).normal();
  cv::Vec3f ref_cv_normal = _ref_cv_normals.at<cv::Vec3f>(u, v);
  Eigen::Vector3f ref_normal =
      Eigen::Vector3f(ref_cv_normal[0], ref_cv_normal[1], ref_cv_normal[2]);
  Eigen::Vector3f normal_error = curr_normal - ref_normal;

  error.head(3) = f_image_uv * normal_error;
  /// depth error
  float depth_error = _curr_depth.at<float>(u, v) - _ref_depth.at<float>(u, v);
  error(3) = f_image_uv * depth_error;
  /// color error
  float intensity_error = curr_color - ref_color;
  error(4) = f_image_uv * intensity_error;

  auto predicted_point = _world_to_camera_pose * _curr_cloud->at(idx).point();
  auto predicted_normal = _world_to_camera_pose * curr_normal;

  /// ****** Computing Jone *****

  /// Full (Slower, but more readable) version
  // Jt (transformation)
  Matrix7_6f Jt;
  Jt.setZero();
  Jt.block<3, 3>(0, 0).setIdentity();
  Jt.block<3, 3>(0, 3) = skew(-predicted_point);
  Jt.block<3, 3>(3, 3) = skew(-predicted_normal);
  // Jt.block<1,3>(6,3) = zeros(3,1);

  //    std::cerr << "Jt:\n" << Jt << std::endl;

  // projection
  Eigen::Vector3f phom = _camera_matrix * predicted_point;
  float iz = 1. / phom.z();
  float iz2 = iz * iz;

  /// Jp (projection)
  Matrix7f Jp;
  Jp.setIdentity();
  Jp.block<3, 3>(0, 0) << iz, 0, -phom.x() * iz2, 0, iz, -phom.y() * iz2, 0, 0,
      1;

  /// K (extended camera matrix)
  Matrix7f K;
  K.setIdentity();
  K.block<3, 3>(0, 0) = _camera_matrix;

  /// J one
  Matrix7_6f Jone = Jp * K * Jt;

  /// retrieve sobel terms for J_img
  cv::Vec3f cv_normal_sobel_u = _normal_sobel_u.at<cv::Vec3f>(u, v);
  Eigen::Vector3f normal_sobel_u(cv_normal_sobel_u[0], cv_normal_sobel_u[1],
                                 cv_normal_sobel_u[2]);
  cv::Vec3f cv_normal_sobel_v = _normal_sobel_v.at<cv::Vec3f>(u, v);
  Eigen::Vector3f normal_sobel_v(cv_normal_sobel_v[0], cv_normal_sobel_v[1],
                                 cv_normal_sobel_v[2]);
  float f_sobel_u = 0;  // _f_sobel_u.at<float>(u,v);
  float f_sobel_v = 0;  // _f_sobel_v.at<float>(u,v);
  float d_sobel_u = _d_sobel_u.at<float>(u, v);
  float d_sobel_v = _d_sobel_v.at<float>(u, v);
  float color_sobel_u = _color_sobel_u.at<float>(u, v);
  float color_sobel_v = _color_sobel_v.at<float>(u, v);

  if (cv_normal_sobel_u != cv_normal_sobel_u ||
      cv_normal_sobel_v != cv_normal_sobel_v || f_sobel_u != f_sobel_u ||
      f_sobel_v != f_sobel_v || d_sobel_u != d_sobel_u ||
      d_sobel_v != d_sobel_v || color_sobel_u != color_sobel_u ||
      color_sobel_v != color_sobel_v)
    return false;

  /// J_IMG
  Matrix5_7f J_img;
  J_img.setZero();

  /// Normal Part of J_IMG
  // den/du
  J_img.block<3, 1>(0, 0) =
      f_sobel_u * normal_error - f_image_uv * normal_sobel_u;
  // den/dv
  J_img.block<3, 1>(0, 1) =
      f_sobel_v * normal_error - f_image_uv * normal_sobel_v;
  // den/dd
  // J_img.block<3,1>(0,2) = Eigen::Vector3f::Zero();
  // den/di
  // J_img.block<3,1>(0,3) = Eigen::Vector3f::Zero();
  // den/dn
  J_img.block<3, 3>(0, 4) = f_image_uv * Eigen::Matrix3f::Identity();

  /// Depth Part of J_IMG
  // ded/du
  J_img(3, 0) = f_sobel_u * depth_error - f_image_uv * d_sobel_u;
  // ded/dv
  J_img(3, 1) = f_sobel_v * depth_error - f_image_uv * d_sobel_v;
  // ded/dd
  J_img(3, 2) = f_image_uv;
  // ded/di
  // J_img(3,2) = 0;
  // ded/dn
  // J_img.block<1,3>(3,3) = Eigen::Vector3f::Zero();

  /// Intensity Part of J_IMG
  // dei/du
  J_img(4, 0) = f_sobel_u * intensity_error - f_image_uv * color_sobel_u;
  // dei/dv
  J_img(4, 1) = f_sobel_v * intensity_error - f_image_uv * color_sobel_v;
  // dei/dd
  // J_img(4,2) = 0;
  // dei/di
  J_img(4, 2) = f_image_uv;
  // dei/dn
  // J_img.block<1,3>(4,3) = Eigen::Vector3f::Zero();

  // std::cerr << "Jimg:\n" << J_img << std::endl;

  jacobian = J_img * Jone;
  return true;
}

bool PDPSolver::errorAndJacobian(Vector5f& error, Matrix5_6f& jacobian,
                                 const Eigen::Vector4f& world_point,
                                 const Eigen::Vector3f& world_point_normal) {
  Eigen::Vector4f predicted_image_point;
  bool is_good = _camera.projectPoint(predicted_image_point, world_point);
  if (!is_good) return false;

  if (world_point != world_point || world_point_normal != world_point_normal)
    return false;

  int v = round(predicted_image_point.x());
  int u = round(predicted_image_point.y());
  float f_image_uv = 1;  // _f_image.at<float>(u,v);
  float d = _reference_depth_image->at<float>(u, v);
  float color = _reference_color_image->at<float>(u, v);

  if (f_image_uv != f_image_uv || d != d || color != color) return false;

  /// normal error
  Eigen::Vector3f world_point_wo_color = world_point.head(3);
  Eigen::Vector3f predicted_point =
      _camera.worldToCameraPose() * world_point_wo_color;
  Eigen::Vector3f predicted_normal =
      _camera.worldToCameraPose().linear() * world_point_normal;
  cv::Vec3f cv_reference_point_normal =
      _reference_depth_image_normals->at<cv::Vec3f>(u, v);
  if (cv_reference_point_normal != cv_reference_point_normal) return false;
  Eigen::Vector3f normal_error =
      (predicted_normal - Eigen::Vector3f(cv_reference_point_normal[0],
                                          cv_reference_point_normal[1],
                                          cv_reference_point_normal[2]));
  error.head(3) = f_image_uv * normal_error;
  /// depth error
  float depth_error = (predicted_image_point.z() - d);
  error(3) = f_image_uv * depth_error;
  /// color error
  float intensity_error = (world_point(3) - color);
  error(4) = f_image_uv * intensity_error;

  //    std::cerr << "error: " << error.transpose() << std::endl;

  /// ****** Computing Jone *****

  /// Full (Slower, but more readable) version
  // Jt (transformation)
  Matrix7_6f Jt;
  Jt.setZero();
  Jt.block<3, 3>(0, 0).setIdentity();
  Jt.block<3, 3>(0, 3) = skew(-predicted_point);
  Jt.block<3, 3>(3, 3) = skew(-predicted_normal);
  // Jt.block<1,3>(6,3) = zeros(3,1);

  //    std::cerr << "Jt:\n" << Jt << std::endl;

  // projection
  Eigen::Vector3f phom = _camera.cameraMatrix() * predicted_point;
  float iz = 1. / phom.z();
  float iz2 = iz * iz;

  /// Jp (projection)
  Matrix7f Jp;
  Jp.setIdentity();
  Jp.block<3, 3>(0, 0) << iz, 0, -phom.x() * iz2, 0, iz, -phom.y() * iz2, 0, 0,
      1;

  /// K (extended camera matrix)
  Matrix7f K;
  K.setIdentity();
  K.block<3, 3>(0, 0) = _camera.cameraMatrix();

  /// J one
  Matrix7_6f Jone = Jp * K * Jt;

  /// retrieve sobel terms for J_img
  cv::Vec3f cv_normal_sobel_u = _normal_sobel_u.at<cv::Vec3f>(u, v);
  Eigen::Vector3f normal_sobel_u(cv_normal_sobel_u[0], cv_normal_sobel_u[1],
                                 cv_normal_sobel_u[2]);
  cv::Vec3f cv_normal_sobel_v = _normal_sobel_v.at<cv::Vec3f>(u, v);
  Eigen::Vector3f normal_sobel_v(cv_normal_sobel_v[0], cv_normal_sobel_v[1],
                                 cv_normal_sobel_v[2]);
  float f_sobel_u = 0;  // _f_sobel_u.at<float>(u,v);
  float f_sobel_v = 0;  // _f_sobel_v.at<float>(u,v);
  float d_sobel_u = _d_sobel_u.at<float>(u, v);
  float d_sobel_v = _d_sobel_v.at<float>(u, v);
  float color_sobel_u = _color_sobel_u.at<float>(u, v);
  float color_sobel_v = _color_sobel_v.at<float>(u, v);

  if (cv_normal_sobel_u != cv_normal_sobel_u ||
      cv_normal_sobel_v != cv_normal_sobel_v || f_sobel_u != f_sobel_u ||
      f_sobel_v != f_sobel_v || d_sobel_u != d_sobel_u ||
      d_sobel_v != d_sobel_v || color_sobel_u != color_sobel_u ||
      color_sobel_v != color_sobel_v)
    return false;

  /// J_IMG
  Matrix5_7f J_img;
  J_img.setZero();

  /// Normal Part of J_IMG
  // den/du
  J_img.block<3, 1>(0, 0) =
      f_sobel_u * normal_error - f_image_uv * normal_sobel_u;
  // den/dv
  J_img.block<3, 1>(0, 1) =
      f_sobel_v * normal_error - f_image_uv * normal_sobel_v;
  // den/dd
  // J_img.block<3,1>(0,2) = Eigen::Vector3f::Zero();
  // den/di
  // J_img.block<3,1>(0,3) = Eigen::Vector3f::Zero();
  // den/dn
  J_img.block<3, 3>(0, 4) = f_image_uv * Eigen::Matrix3f::Identity();

  /// Depth Part of J_IMG
  // ded/du
  J_img(3, 0) = f_sobel_u * depth_error - f_image_uv * d_sobel_u;
  // ded/dv
  J_img(3, 1) = f_sobel_v * depth_error - f_image_uv * d_sobel_v;
  // ded/dd
  J_img(3, 2) = f_image_uv;
  // ded/di
  // J_img(3,2) = 0;
  // ded/dn
  // J_img.block<1,3>(3,3) = Eigen::Vector3f::Zero();

  /// Intensity Part of J_IMG
  // dei/du
  J_img(4, 0) = f_sobel_u * intensity_error - f_image_uv * color_sobel_u;
  // dei/dv
  J_img(4, 1) = f_sobel_v * intensity_error - f_image_uv * color_sobel_v;
  // dei/dd
  // J_img(4,2) = 0;
  // dei/di
  J_img(4, 2) = f_image_uv;
  // dei/dn
  // J_img.block<1,3>(4,3) = Eigen::Vector3f::Zero();

  // std::cerr << "Jimg:\n" << J_img << std::endl;

  jacobian = J_img * Jone;
  return true;
}

void PDPSolver::linearize(bool keep_outliers) {
  _H.setZero();
  _b.setZero();
  _num_inliers = 0;
  _chi_inliers = 0;
  _chi_outliers = 0;
  Matrix5f omega;
  omega.setIdentity();
  // omega *= 100; //normal part
  //        omega.setZero();
  // omega(3,3)=10000; //depth part
  // omega(3,3) = 0;
  // omega(4,4) = 0;

  for (int i = 0; i < _world_points->size(); ++i) {
    Vector5f e;
    e.setZero();
    Matrix5_6f J;
    J.setZero();
    bool inside = errorAndJacobian(e, J, (*_world_points)[i],
                                   (*_world_points_normals)[i]);

    if (!inside) {
      continue;
    }

    //      std::cerr << "error: "<< e.transpose() << std::endl;

    float chi = e.dot(e);
    _chi_inliers += chi;
    float lambda = 1;
    /*      bool is_inlier=true;
    if (chi>_kernel_thereshold){
      lambda=sqrt(_kernel_thereshold/chi);
      is_inlier=false;
      _chi_outliers+=chi;
    } else {
      _chi_inliers+=chi;
      _num_inliers++;
    }
    if (is_inlier || keep_outliers){*/
    _H += J.transpose() * omega * J * lambda;
    _b += J.transpose() * omega * e * lambda;
    //}
  }
}

Eigen::Isometry3f PDPSolver::oneRound(bool keep_outliers) {
  using namespace std;
  linearize(keep_outliers);
  _H += Matrix6f::Identity() * _damping;

  cerr << " chi_inliers: \t\t\t\t\t" << _chi_inliers;
  //    cerr << "\n num_inliers: " << _num_inliers;
  cerr << endl;

  cerr << "H:\n" << _H << endl;
  cerr << "b: " << _b.transpose() << endl;
  // compute a solution
  Vector6f dx = _H.ldlt().solve(-_b);
  return v2tEuler(dx);
}
}
