#include "pdp_solver.h"

#include <Eigen/Cholesky>
#include <iostream>
#include <opencv2/core/eigen.hpp>
#include <vector>

namespace srrg_projective_icp {
using namespace srrg_core_map;

PDPSolver::PDPSolver(bool show_images)
    : _show_images(show_images) {
  _projector_ptr=0;
  _damping = 1.f;
}
  void PDPSolver::setProjector(const PDPProjector *projector) { 
    _projector_ptr=projector;
    _cols=_projector_ptr->imageCols();
    _rows=_projector_ptr->imageRows();
    _min_depth=_projector_ptr->minDistance();
    _max_depth=_projector_ptr->maxDistance();
    _K=_projector_ptr->K();
  }
  
void PDPSolver::updateProjections(Target which_cloud) {
  switch (which_cloud) {
    case Target::STATIC:
      if (!this->staticModel()) throw std::runtime_error("no static model");
      // _projector_ptr->project(_static_depth, _static_indices,
      //                         Eigen::Isometry3f::Identity(), *_reference);

      // _static_depth.setTo(0.0f, _static_depth > 1e8f);
      _camera_matrix = _projector_ptr->K();
      
      _projector_ptr->project(_static_full, _static_indices,
      			      Eigen::Isometry3f::Identity(), *_reference);      

      for (int r=0; r<_static_full.rows; ++r) {
	srrg_core::Vec5f* datum_ptr=_static_full.ptr<srrg_core::Vec5f>(r);
	for (int c=0; c<_static_full.cols; ++c,  ++datum_ptr)
	  if((*datum_ptr)[1]>1e8f)
	    (*datum_ptr)[1]=0.0f;
      }
	
      //      computeCvImages(Target::STATIC, _static_indices, *_reference);
      computeStaticSobels();

      // if (_show_images) {
      //   cv::imshow("static depth", _static_depth * 10);
      //   cv::imshow("static gray image", _static_gray_image);
      // }
      break;
    case Target::MOVING:
      if (!this->movingModel()) throw std::runtime_error("no moving model");
      // _static_projection_updated = false;
      _projector_ptr->project(_moving_depth, _moving_indices, this->_T,
                              *_current);

      _moving_depth.setTo(0.0f, _moving_depth > 1e8f);
      computeCvImages(Target::MOVING, _moving_indices, *_current);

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
  sparse_current_model=*cloud;
  BaseSolver::setMovingModel(&sparse_current_model);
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

void PDPSolver::computeStaticSobels() {

  cv::Sobel(_static_full, _static_full_derivative_u, CV_32F, 1, 0, 3, 1, 0,
            cv::BORDER_DEFAULT);
  cv::Sobel(_static_full, _static_full_derivative_v, CV_32F, 0, 1, 3, 1, 0,
            cv::BORDER_DEFAULT);

  
  // cv::Sobel(_static_depth, _d_sobel_u, CV_32F, 1, 0, 3, 1, 0,
  //           cv::BORDER_DEFAULT);
  // cv::Sobel(_static_depth, _d_sobel_v, CV_32F, 0, 1, 3, 1, 0,
  //           cv::BORDER_DEFAULT);

  // cv::Sobel(_static_gray_image, _color_sobel_u, CV_32F, 1, 0, 3, 1, 0,
  //           cv::BORDER_DEFAULT);
  // cv::Sobel(_static_gray_image, _color_sobel_v, CV_32F, 0, 1, 3, 1, 0,
  //           cv::BORDER_DEFAULT);

  // _normal_sobel_u.create(_static_cv_normals.rows, _static_cv_normals.cols);
  // _normal_sobel_v.create(_static_cv_normals.rows, _static_cv_normals.cols);

  // cv::Sobel(_static_cv_normals, _normal_sobel_u, CV_32F, 1, 0, 3, 1, 0,
  //           cv::BORDER_DEFAULT);
  // cv::Sobel(_static_cv_normals, _normal_sobel_v, CV_32F, 0, 1, 3, 1, 0,
  //           cv::BORDER_DEFAULT);

  // _static_normals = CvToEigen(_static_cv_normals);
  // _static_normal_sobel_u = CvToEigen(_normal_sobel_u);
  // _static_normal_sobel_v = CvToEigen(_normal_sobel_v);

  // if (!_show_images) { return; }

  // cv::imshow("_d_sobel_v", _d_sobel_v);
  // cv::imshow("_d_sobel_u", _d_sobel_u);

  // cv::imshow("_color_sobel_v", _color_sobel_v);
  // cv::imshow("_color_sobel_u", _color_sobel_u);

  // cv::imshow("_normal_sobel_u", _normal_sobel_u);
  // cv::imshow("_normal_sobel_v", _normal_sobel_v);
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

  // auto blur_size = cv::Size(3, 3);
  // cv::blur(*grey_image, *grey_image, blur_size);
  // cv::blur(*grey_image, *grey_image, blur_size);
  // cv::blur(*grey_image, *grey_image, blur_size);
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
  using namespace srrg_core;
  
  int idx = _moving_indices.at<int>(u, v);
  int static_idx = _static_indices.at<int>(u, v);
  if (idx < 0 || static_idx < 0) { return false; }

  const Vec5f& static_data = _static_full.at<Vec5f>(u,v);
  const float& static_intensity = static_data[0];
  const float& static_depth = static_data[1];
  if (static_depth>1e8)
    return false;
  
  const Eigen::Vector3f static_normal(static_data[2],
				      static_data[3],
                                      static_data[4]);

  
  float moving_color = _moving_gray_image.at<float>(u, v);
  //  float static_color = _static_gray_image.at<float>(u, v);

  /// normal error
  cv::Vec3f moving_cv_normal = _moving_cv_normals.at<cv::Vec3f>(u, v);
  Eigen::Vector3f moving_normal = Eigen::Vector3f(
      moving_cv_normal[0], moving_cv_normal[1], moving_cv_normal[2]);

  // /// retrieve sobel terms for J_img
  // float d_sobel_u = _d_sobel_u.at<float>(u, v);
  // float d_sobel_v = _d_sobel_v.at<float>(u, v);
  // float color_sobel_u = _color_sobel_u.at<float>(u, v);
  // float color_sobel_v = _color_sobel_v.at<float>(u, v);

  /// ****** Computing errors *****
  /// depth error
  float depth_error =
      _moving_depth.at<float>(u, v) - static_depth;
  if (fabs(depth_error) > 1e8f) { depth_error = 0.00f; }
  error(0) = depth_error;

  /// color error
  error(1) = moving_color - static_intensity;

  /// normal error
  Eigen::Vector3f normal_error = moving_normal - static_normal;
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

  const Vec5f& du = _static_full_derivative_u.at<Vec5f>(u,v);
  const Vec5f& dv = _static_full_derivative_v.at<Vec5f>(u,v);
  
  Eigen::Matrix<float, 5, 2> J_img;
  J_img <<
    -du[1], -dv[1],
    -du[0], -dv[0],
    -du[2], -dv[2],
    -du[3], -dv[3],
    -du[4], -dv[4];
    
  
  // J_img.setZero();
  // J_img(0, 0) = -d_sobel_u;
  // J_img(1, 0) = -color_sobel_u;
  // J_img.block<3, 1>(2, 0) = -_static_normal_sobel_u(u, v);
  // J_img(0, 1) = -d_sobel_v;
  // J_img(1, 1) = -color_sobel_v;
  // J_img.block<3, 1>(2, 1) = -_static_normal_sobel_v(u, v);

  /// ****** Computing jacobian *****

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

    const float max_error = 2;
    float lambda = 1;
    Vector5f e;
    Matrix5_6f J;
    int call_count=0;
    for (int r = 0; r < _static_full.rows; ++r) {
      for (int c = 0; c < _static_full.cols; ++c) {
	e.setZero();
	J.setZero();

	if (!errorAndJacobian(e, J, r, c)) { continue; }

	float chi = e.dot(e);

	if(chi > max_error) {
      	  lambda = sqrt(max_error/chi);
	}
      
	_error += chi;
	_chi_inliers += chi;
	_H += J.transpose() * omega * J * lambda;
	_b += J.transpose() * omega * e * lambda;
      }
    }
    _error = _chi_inliers;
  }

  void PDPSolver::rectum() {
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

    const float max_error = 2;
    float lambda = 1;
    Vector5f e;
    Matrix5_6f J;
    int call_count=0;
    for (size_t i=0; i<sparse_current_model.size(); ++i) {
      e.setZero();
      J.setZero();
      if (!errorAndJacobian(e, J, sparse_current_model[i])) {
	continue;
      }

      float chi = e.dot(e);

      if(chi > max_error) {
	lambda = sqrt(max_error/chi);
      }
      
      _error += chi;
      _chi_inliers += chi;
      _H += J.transpose() * omega * J * lambda;
      _b += J.transpose() * omega * e * lambda;
    }
    _error = _chi_inliers;
  }

  void PDPSolver::fetchPredictionAndDerivatives(Vector5f& prediction,
						Matrix5_2f& J_img,
						const Eigen::Vector2f image_point) {
    using namespace srrg_core;
    
    int u=std::round(image_point.y());
    int v=std::round(image_point.x());
    const Vec5f& du = _static_full_derivative_u.at<Vec5f>(u,v);
    const Vec5f& dv = _static_full_derivative_v.at<Vec5f>(u,v);
    const Vec5f& val= _static_full.at<Vec5f>(u,v);

    prediction <<
      val[0], val[1], val[2], val[3], val[4];
    J_img <<
      -du[0], -dv[0],
      -du[1], -dv[1],
      -du[2], -dv[2],
      -du[3], -dv[3],
      -du[4], -dv[4];

  }
  

  bool PDPSolver::errorAndJacobian(Vector5f& error,
				   Matrix5_6f& jacobian,
				   const srrg_core::RichPoint& full_point) {
    // remap the point
    const float intensity=full_point.rgb().norm();
    const Eigen::Vector3f robot_point=_T*full_point.point();
    const Eigen::Vector3f predicted_normal=_T.linear()*full_point.normal();
    
    // if behind or too far, do nothing
    const float z=robot_point.z();
    if (z<_min_depth ||z>_max_depth)
      return false;

    // project the point
    const float iz=1./z;
    const Eigen::Vector3f camera_point=_K*robot_point;
    const Eigen::Vector2f image_point(camera_point.x()*iz, camera_point.y()*iz);
    const float& col=image_point.x();
    const float& row=image_point.y();
    
    const int u=std::round(image_point.y());
    const int v=std::round(image_point.x());

    // if outside the image, do nothing
    if (v<0 || v>=_cols||
	u<0 || u>=_rows)
      return false;

      
    // check if the point in the static image is valid
    int static_idx=_static_indices.at<int>(u,v);
    if (static_idx<0)
      return false;

    // compute the rotational part of the pose jacobian, the translation is the identity
    const Eigen::Matrix3f J_pose_R=skew(-robot_point);

    
    // extract values from hom for readability
    const float iz2=iz*iz;

    // extrach the valiues from camera matrix
    const float& fx=_K(0,0);
    const float& fy=_K(1,1);
    const float& cx=_K(0,2);
    const float& cy=_K(1,2);


    // computes J_hom*K explicitly to avoid matrix multiplication
    // and stores it in the right part of J_proj
    Matrix2_6f J_proj;
    J_proj.setZero();
    // fill the left 2x3 block of J_proj=J_hom*K
    J_proj(0,0)=fx*iz;
    J_proj(1,1)=fy*iz;
    J_proj(0,2)=cx-camera_point.x()*iz2;
    J_proj(1,2)=cy-camera_point.y()*iz2;
    
    // fill the right 2x3 block of J_proj= J_hom*K*J_pose_R;
    J_proj.block<2,3>(0,3)=J_proj.block<2,3>(0,0)*J_pose_R;

    // fetch the image derivatives
    Matrix5_2f image_derivatives;
    fetchPredictionAndDerivatives(error,
				  image_derivatives,
				  image_point);

    // subtract the projected value from fetched value to get error
    error(0)-=intensity;
    error(1)-=z;
    error.block<1,3>(2,0)-=predicted_normal;
    
    // chain rule to get the jacobian 
    jacobian=image_derivatives*J_proj;
  
    // massage the jacobian by subtracting the derivatives of the projected quantities

    // J_depth/dPert -= [0 0 1 <last row of skew>]
    jacobian.block<1,3>(1,3)-=J_pose_R.row(2);
    jacobian(1,2)-=1;
  
    // J_normal/dPert -= -skew(predicted normal)
    jacobian.block<3,3>(2,3)+=skew(predicted_normal);
    return true;
  }

void PDPSolver::oneRound(bool keep_outliers) {
  updateProjections(Target::MOVING);
  linearize();
  //rectum();
  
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
