#include "pdp_solver.h"

#include <Eigen/Cholesky>
#include <iostream>
#include <opencv2/core/eigen.hpp>
#include <vector>

namespace srrg_projective_icp {
using namespace srrg_core_map;

template <typename T>
T** allocMatrix(int rows, int cols) {
  T* linear_buffer = new T[rows * cols];
  T** row_ptrs = new T*[rows];
  for (int r = 0; r < rows; r++) {
    row_ptrs[r] = linear_buffer + r * cols;
  }
  return row_ptrs;
}

template <typename T>
void freeMatrix(T** m) {
  delete m[0];
  delete m;
}

PDPSolver::PDPSolver(const PDPProjector::ConstPtr projector, bool show_images)
    : _projector_ptr(projector), _show_images(show_images) {
  _damping = 1.f;
  _use_things = false;
  if (_use_things) {
    int rows = projector->imageRows();
    int cols = projector->imageCols();
    _fixed_thing = allocMatrix<ThingsINeedFromFixed>(rows, cols);
    _moving_thing = allocMatrix<ThingsINeedFromMoving>(rows, cols);
  }
}

void PDPSolver::updateProjections(Target which_cloud) {
  switch (which_cloud) {
    case Target::STATIC:
      if (!this->staticModel()) throw std::runtime_error("no static model");
      _projector_ptr->project(_static_depth, _static_indices,
                              Eigen::Isometry3f::Identity(), *_reference);
      _static_depth.setTo(0.0f, _static_depth > 1e8f);
      _camera_matrix = _projector_ptr->K();

      if (_use_things)
        packThingsINeedFromFixed(_fixed_thing, _static_depth, _static_indices,
                                 *_reference);
      else {
        computeCvImages(Target::STATIC, _static_indices, *_reference);
        computeStaticSobels();
      }

      if (_show_images) {
        cv::imshow("static depth", _static_depth * 10);
        cv::imshow("static gray image", _static_gray_image);
      }
      break;
    case Target::MOVING:
      if (!this->movingModel()) throw std::runtime_error("no moving model");
      // _static_projection_updated = false;
      _projector_ptr->project(_moving_depth, _moving_indices, this->_T,
                              *_current);

      if (_use_things)
        packThingsINeedFromMoving(_moving_thing, _moving_depth, _moving_indices,
                                  *_current, this->_T);
      else {
        _moving_depth.setTo(0.0f, _moving_depth > 1e8f);
        computeCvImages(Target::MOVING, _moving_indices, *_current);
      }

      showProjectionDifference();
      break;
  }
}

void PDPSolver::showProjectionDifference() const {
  if (!_show_images) { return; }
  // show the color difference
  std::vector<cv::Mat> channels;
  channels.push_back(
      cv::Mat::zeros(_moving_depth.size(), _moving_depth.type()));
  channels.push_back(0.2f * _moving_depth);
  channels.push_back(0.2f * _static_depth);
  cv::Mat colored_diff;
  cv::merge(channels, colored_diff);
  cv::imshow("color_diff", colored_diff);
}

void PDPSolver::setMovingModel(const Cloud* cloud) {
  BaseSolver::setMovingModel(cloud);
}

void PDPSolver::setStaticModel(const Cloud* cloud) {
  BaseSolver::setStaticModel(cloud);
  updateProjections(Target::STATIC);
}

PDPSolver::EigenNormalMat PDPSolver::CvToEigen(const Float3Image& input) const {
  Eigen::Matrix<Eigen::Vector3f, Eigen::Dynamic, Eigen::Dynamic> eigen_mat(
      input.rows, input.cols);
  for (int r = 0; r < input.rows; ++r) {
    const cv::Vec3f* cv_normal = input.ptr<const cv::Vec3f>(r);
    for (int c = 0; c < input.cols; ++c, ++cv_normal) {
      const cv::Vec3f& normal = *cv_normal;
      eigen_mat(r, c) = Eigen::Vector3f(normal[0], normal[1], normal[2]);
    }
  }
  return eigen_mat;
}

void PDPSolver::packThingsINeedFromMoving(ThingsINeedFromMoving** things_image,
                                          const FloatImage& depth_image,
                                          const IntImage& indices_image,
                                          const Cloud& cloud,
                                          const Eigen::Isometry3f& transform) {
  int rows = depth_image.rows;
  int cols = depth_image.cols;
  for (int r = 0; r < rows; ++r) {
    const int* index_ptr = indices_image.ptr<int>(r);
    const float* depth_ptr = depth_image.ptr<float>(r);
    ThingsINeedFromMoving* things_ptr = things_image[r];
    for (int c = 0; c < cols; ++c, ++index_ptr, ++depth_ptr, ++things_ptr) {
      const int idx = *index_ptr;
      ThingsINeedFromMoving& things = *things_ptr;
      if (idx < 0) {
        things.reset();
        continue;
      }
      things.is_good = true;
      const RichPoint& point = cloud[idx];
      things.intensity = point.rgb().norm();
      things.depth = *depth_ptr;
      things.normal = transform.linear() * point.normal();
      things.point = point.point();
    }
  }
}

void PDPSolver::packThingsINeedFromFixed(ThingsINeedFromFixed** things_image,
                                         const FloatImage& depth_image,
                                         const IntImage& indices_image,
                                         const Cloud& cloud) {
  int rows = depth_image.rows;
  int cols = depth_image.cols;
  FloatImage intensity_image;
  Float3Image normals_image;
  normals_image.create(rows, cols);
  intensity_image.create(rows, cols);
  for (int r = 0; r < rows; ++r) {
    const int* index_ptr = indices_image.ptr<int>(r);
    const float* depth_ptr = depth_image.ptr<float>(r);
    float* intensity_ptr = intensity_image.ptr<float>(r);
    cv::Vec3f* normals_ptr = normals_image.ptr<cv::Vec3f>(r);
    ThingsINeedFromFixed* things_ptr = things_image[r];
    for (int c = 0; c < cols; ++c, ++index_ptr, ++depth_ptr, ++things_ptr,
             ++intensity_ptr, ++normals_ptr) {
      const int idx = *index_ptr;
      ThingsINeedFromFixed& things = *things_ptr;
      if (idx < 0) {
        things.reset();
        continue;
      }
      things.is_good = true;
      const RichPoint& point = cloud[idx];
      things.intensity = *intensity_ptr = point.rgb().norm();
      things.depth = *depth_ptr;
      const Eigen::Vector3f& n = point.normal();
      things.normal = n;
      things.point = point.point();
      *normals_ptr = cv::Vec3f(n.x(), n.y(), n.z());
    }
  }

  FloatImage depth_sobel_u;
  FloatImage depth_sobel_v;
  FloatImage intensity_sobel_u;
  FloatImage intensity_sobel_v;
  Float3Image normals_sobel_u;
  Float3Image normals_sobel_v;

  cv::Sobel(depth_image, depth_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(depth_image, depth_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  cv::Sobel(intensity_image, intensity_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(intensity_image, intensity_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  normals_sobel_u.create(rows, cols);
  normals_sobel_v.create(rows, cols);

  cv::Sobel(normals_image, normals_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(normals_image, normals_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  for (int r = 0; r < rows; ++r) {
    ThingsINeedFromFixed* things_ptr = things_image[r];
    float* depth_sobel_u_ptr = depth_sobel_u.ptr<float>(r);
    float* depth_sobel_v_ptr = depth_sobel_v.ptr<float>(r);
    float* intensity_sobel_u_ptr = intensity_sobel_u.ptr<float>(r);
    float* intensity_sobel_v_ptr = intensity_sobel_v.ptr<float>(r);
    cv::Vec3f* normals_sobel_u_ptr = normals_sobel_u.ptr<cv::Vec3f>(r);
    cv::Vec3f* normals_sobel_v_ptr = normals_sobel_v.ptr<cv::Vec3f>(r);
    for (int c = 0; c < cols; ++c, ++things_ptr, ++depth_sobel_u_ptr,
             ++depth_sobel_v_ptr, ++intensity_sobel_u_ptr,
             ++intensity_sobel_v_ptr, ++normals_sobel_u_ptr,
             ++normals_sobel_v_ptr) {
      ThingsINeedFromFixed& things = *things_ptr;
      if (!things.is_good) { continue; }
      things.depth_derivative_u = *depth_sobel_u_ptr;
      things.depth_derivative_v = *depth_sobel_v_ptr;
      things.intensity_derivative_u = *intensity_sobel_u_ptr;
      things.intensity_derivative_v = *intensity_sobel_v_ptr;
      const cv::Vec3f& nu = *normals_sobel_u_ptr;
      const cv::Vec3f& nv = *normals_sobel_v_ptr;
      things.normal_derivative_u = Eigen::Vector3f(nu[0], nu[1], nu[2]);
      things.normal_derivative_v = Eigen::Vector3f(nv[0], nv[1], nv[2]);
      if(things.normal_derivative_u != things.normal_derivative_u ||
	 things.normal_derivative_v != things.normal_derivative_v)
	things.is_good = false;
    }
  }
}

void PDPSolver::computeStaticSobels() {
  cv::Sobel(_static_depth, _d_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(_static_depth, _d_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  cv::Sobel(_static_gray_image, _color_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(_static_gray_image, _color_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  _normal_sobel_u.create(_static_cv_normals.rows, _static_cv_normals.cols);
  _normal_sobel_v.create(_static_cv_normals.rows, _static_cv_normals.cols);

  cv::Sobel(_static_cv_normals, _normal_sobel_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(_static_cv_normals, _normal_sobel_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  _static_normals = CvToEigen(_static_cv_normals);
  _static_normal_sobel_u = CvToEigen(_normal_sobel_u);
  _static_normal_sobel_v = CvToEigen(_normal_sobel_v);

  if (!_show_images) { return; }

  cv::imshow("_d_sobel_v", _d_sobel_v);
  cv::imshow("_d_sobel_u", _d_sobel_u);

  cv::imshow("_color_sobel_v", _color_sobel_v);
  cv::imshow("_color_sobel_u", _color_sobel_u);

  cv::imshow("_normal_sobel_u", _normal_sobel_u);
  cv::imshow("_normal_sobel_v", _normal_sobel_v);
}

void PDPSolver::computeCvImages(Target target,
                                const IntImage& indices,
                                const Cloud& cloud) {
  cv::Mat* grey_image = 0;
  cv::Mat* normal_image = 0;
  switch (target) {
    case Target::STATIC:
      grey_image = &_static_gray_image;
      normal_image = &_static_cv_normals;
      break;
    case Target::MOVING:
      grey_image = &_moving_gray_image;
      normal_image = &_moving_cv_normals;
      break;
  }
  int rows = indices.rows;
  int cols = indices.cols;
  grey_image->create(rows, cols, grey_image->type());
  normal_image->create(rows, cols, normal_image->type());

  for (int r = 0; r < rows; ++r) {
    cv::Vec3f* cv_normal = normal_image->ptr<cv::Vec3f>(r);
    float* cv_intensity = grey_image->ptr<float>(r);
    for (int c = 0; c < cols; ++c, ++cv_normal, ++cv_intensity) {
      const int idx = indices.at<int>(r, c);
      if (idx < 0) {
        *cv_normal = cv::Vec3f(0.f, 0.f, 0.f);
        *cv_intensity = 0.f;
        continue;
      }
      *cv_intensity = cloud[idx].rgb().norm();  // rectalpain
      const Eigen::Vector3f& normal = cloud[idx].normal();
      *cv_normal = cv::Vec3f(normal.x(), normal.y(), normal.z());
    }
  }

  auto blur_size = cv::Size(3, 3);
  cv::blur(*grey_image, *grey_image, blur_size);
  cv::blur(*grey_image, *grey_image, blur_size);
  cv::blur(*grey_image, *grey_image, blur_size);
  showImages(target);
}

void PDPSolver::showImages(Target target) const {
  if (!_show_images) { return; }
  const cv::Mat* grey_image = 0;
  const cv::Mat* normal_image = 0;
  std::string prefix = "";
  switch (target) {
    case Target::MOVING: {
      grey_image = &_moving_gray_image;
      normal_image = &_moving_cv_normals;
      prefix = "moving_";
      break;
    }
    case Target::STATIC: {
      grey_image = &_static_gray_image;
      normal_image = &_static_cv_normals;
      prefix = "static_";
      break;
    }
  }
  cv::imshow(prefix + "grey_image", *grey_image);
  cv::imshow(prefix + "normal_image", *normal_image);
}

bool PDPSolver::errorAndJacobian(Vector5f& error,
                                 Matrix5_6f& jacobian,
                                 int u,
                                 int v) {
  int idx = _moving_indices.at<int>(u, v);
  int static_idx = _static_indices.at<int>(u, v);
  if (idx < 0 || static_idx < 0) { return false; }

  float moving_color = _moving_gray_image.at<float>(u, v);
  float static_color = _static_gray_image.at<float>(u, v);

  /// normal error
  cv::Vec3f moving_cv_normal = _moving_cv_normals.at<cv::Vec3f>(u, v);
  Eigen::Vector3f moving_normal = Eigen::Vector3f(
      moving_cv_normal[0], moving_cv_normal[1], moving_cv_normal[2]);

  /// retrieve sobel terms for J_img
  float d_sobel_u = _d_sobel_u.at<float>(u, v);
  float d_sobel_v = _d_sobel_v.at<float>(u, v);
  float color_sobel_u = _color_sobel_u.at<float>(u, v);
  float color_sobel_v = _color_sobel_v.at<float>(u, v);

  /// ****** Computing errors *****
  /// depth error
  float depth_error =
      _moving_depth.at<float>(u, v) - _static_depth.at<float>(u, v);
  if (fabs(depth_error) > 1e8f) { depth_error = 0.00f; }
  error(0) = depth_error;

  ///color error
  error(1) = moving_color - static_color;

  /// normal error
  Eigen::Vector3f normal_error = moving_normal - _static_normals(u, v);
  error.tail(3) = normal_error;

  Eigen::Vector3f predicted_point = _T * _current->at(idx).point();

  /// ****** Computing Jone *****

  // projection
  Eigen::Vector3f phom = _camera_matrix * predicted_point;
  float iz = 1. / phom.z();
  float iz2 = iz * iz;

  // Faster way
  Eigen::Matrix3f Jprojection;
  Jprojection << iz, 0, -phom.x() * iz2, 0, iz, -phom.y() * iz2, 0, 0, 1;
  Eigen::Matrix3f JpK = Jprojection * _camera_matrix;

  Matrix7_6f Jone;
  Jone.setZero();

  Jone.block<3, 3>(0, 0) = JpK;
  Jone.block<3, 3>(0, 3) = JpK * skew(-predicted_point);
  Jone.block<3, 3>(3, 3) = skew(-moving_normal);

  /// ****** Computing Jimg *****

  Eigen::Matrix<float, 5, 2> J_img;
  J_img.setZero();
  J_img(0, 0) = -d_sobel_u;
  J_img(1, 0) = -color_sobel_u;
  J_img.block<3, 1>(2, 0) = -_static_normal_sobel_u(u, v);
  J_img(0, 1) = -d_sobel_v;
  J_img(1, 1) = -color_sobel_v;
  J_img.block<3, 1>(2, 1) = -_static_normal_sobel_v(u, v);

  /// ****** Computing jacobian *****

  jacobian = J_img * Jone.block<2, 6>(0, 0);
  jacobian += Jone.block<5, 6>(2, 0);

  return true;
}

bool PDPSolver::errorAndJacobianThings(Vector5f& error,
                                 Matrix5_6f& jacobian,
                                 int u,
                                 int v) {
  
  const ThingsINeedFromFixed& fixed = _fixed_thing[u][v];
  const ThingsINeedFromMoving& moving = _moving_thing[u][v];
  if(!fixed.is_good || !moving.is_good)
    return false;

  float depth_error = moving.depth - fixed.depth;
  if (fabs(depth_error) > 1e8f) { depth_error = 0.00f; }
  error(0) = depth_error;

  ///color error
  error(1) = moving.intensity - fixed.intensity;

  /// normal error
  Eigen::Vector3f normal_error = moving.normal - fixed.normal;
  error.tail(3) = normal_error;

  Eigen::Vector3f predicted_point = _T * moving.point;

  /// ****** Computing Jone *****

  // projection
  Eigen::Vector3f phom = _camera_matrix * predicted_point;
  float iz = 1. / phom.z();
  float iz2 = iz * iz;

  // Faster way
  Eigen::Matrix3f Jprojection;
  Jprojection << iz, 0, -phom.x() * iz2, 0, iz, -phom.y() * iz2, 0, 0, 1;
  Eigen::Matrix3f JpK = Jprojection * _camera_matrix;

  Matrix7_6f Jone;
  Jone.setZero();

  Jone.block<3, 3>(0, 0) = JpK;
  Jone.block<3, 3>(0, 3) = JpK * skew(-predicted_point);
  Jone.block<3, 3>(3, 3) = skew(-moving.normal);

  /// ****** Computing Jimg *****

  Eigen::Matrix<float, 5, 2> J_img;
  J_img.setZero();
  J_img(0, 0) = -fixed.depth_derivative_u;
  J_img(1, 0) = -fixed.intensity_derivative_u;
  J_img.block<3, 1>(2, 0) = -fixed.normal_derivative_u;
  J_img(0, 1) = -fixed.depth_derivative_v;
  J_img(1, 1) = -fixed.intensity_derivative_v;
  J_img.block<3, 1>(2, 1) = -fixed.normal_derivative_v;

  /// ****** Computing jacobian *****

  // std::cerr<< "Jone:\n"<<Jone << std::endl;
  // std::cerr<< "Jimg:\n"<<J_img << std::endl;
  
  jacobian = J_img * Jone.block<2, 6>(0, 0);
  jacobian += Jone.block<5, 6>(2, 0);

  return true;
  
}
  
void PDPSolver::linearize() {
  _H.setZero();
  _b.setZero();
  _num_inliers = 0;
  _chi_inliers = 0;
  _chi_outliers = 0;
  _error = 0;
  Matrix5f omega;
  omega.setIdentity();
  omega(0, 0) = 1;               // depth
  omega(1, 1) = 1;               // intensity
  omega.block<3, 3>(2, 2) *= 1;  // normal

  // precompute part of the error by
  // subctracting the depth and intensity
  // images
  // static FloatImage depth_error = _moving_depth - _static_depth;
  // static FloatImage intensity_error = _moving_gray_image - _static_gray_image;

  float lambda = 1;
  Vector5f e;
  Matrix5_6f J;
  for (int r = 0; r < _static_depth.rows; ++r) {
    // float* depth_error_ptr = depth_error.ptr<float>(r);
    // float* intensity_error_ptr = intensity_error.ptr<float>(r);
    for (int c = 0; c < _static_depth.cols;
         ++c/*, ++depth_error_ptr, ++intensity_error_ptr*/) {
      e.setZero();
      J.setZero();
      // const float& current_depth_error = *depth_error_ptr;
      // const float& intensity_error = *intensity_error_ptr;

      // e(0) = fabs(current_depth_error) > 1e8f ? 0.00f : current_depth_error;
      // e(1) = intensity_error;
      if(_use_things){
	if (!errorAndJacobianThings(e, J, r, c)) { continue; }
      }
      else{
	if (!errorAndJacobian(e, J, r, c)) { continue; }
      }

      float chi = e.dot(e);
      _error += chi;
      _chi_inliers += chi;
      _H += J.transpose() * omega * J * lambda;
      _b += J.transpose() * omega * e * lambda;
    }
  }
  _error = _chi_inliers;
}

void PDPSolver::oneRound(bool keep_outliers) {
  updateProjections(Target::MOVING);
  linearize();
  _H += Matrix6f::Identity() * _damping;

  /*
  cerr << " chi_inliers: \t\t\t\t\t" << _chi_inliers;
  //    cerr << "\n num_inliers: " << _num_inliers;
  cerr << endl;

  cerr << "H:\n" << _H << endl;
  cerr << "b: " << _b.transpose() << endl;
  */
  // compute a solution
  Vector6f dx = _H.ldlt().solve(-_b);

  _T = v2tEuler(dx) * _T;  // <--- CHECK THIS

  // ensure that the computed linear part of _T
  // is a rotation matrix
  Eigen::Matrix3f R = _T.linear();
  Eigen::Matrix3f E = R.transpose() * R;
  E.diagonal().array() -= 1;
  _T.linear() -= 0.5 * R * E;
}
}
