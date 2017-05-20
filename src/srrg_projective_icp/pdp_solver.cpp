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
    _depth_derivative_threshold=0.2;
    _camera_matrix=_projector_ptr->K();
  }
  
  void PDPSolver::updateProjections(Target which_cloud) {
    using namespace srrg_core;
    switch (which_cloud) {
    case Target::STATIC:
      if (!this->staticModel()) throw std::runtime_error("no static model");
      // _projector_ptr->project(_static_depth, _static_indices,
      //                         Eigen::Isometry3f::Identity(), *_reference);

      // _static_depth.setTo(0.0f, _static_depth > 1e8f);
      _camera_matrix = _projector_ptr->K();
      
      _projector_ptr->project(_static_full, _static_indices,
      			      Eigen::Isometry3f::Identity(), *_reference);      

      _mask.create(_static_full.rows, _static_full.cols);
      _mask=0;

      for (int r=0; r<_static_full.rows; ++r) {
	srrg_core::Vec5f* datum_ptr=_static_full.ptr<srrg_core::Vec5f>(r);
	unsigned char* mask_ptr=_mask.ptr<unsigned char>(r);
	int* indices_ptr=_static_indices.ptr<int>(r);
	const Vec5f& datum=*datum_ptr;
	const int index=*indices_ptr;
	for (int c=0; c<_static_full.cols; ++c,  ++datum_ptr, ++mask_ptr, ++indices_ptr) {
	  
	  if(datum[1] > _max_depth || index<0 )
	    *mask_ptr=1;
	}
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
      //computeCvImages(Target::MOVING, _moving_indices, *_current);

      //showProjectionDifference();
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
    using namespace srrg_core;
    cv::Sobel(_static_full, _static_full_derivative_u, CV_32F, 1, 0, 3, 1, 0,
	      cv::BORDER_DEFAULT);
    cv::Sobel(_static_full, _static_full_derivative_v, CV_32F, 0, 1, 3, 1, 0,
	      cv::BORDER_DEFAULT);
    float depth_derivative_threshold=0.1;
    
    // here we need to clear all the entries of sobel
    // where the gradient in depth is too high
    for (int r=0; r<_static_full.rows; ++r){
      Vec5f* du_ptr=_static_full_derivative_u.ptr<Vec5f>(r);
      Vec5f* dv_ptr=_static_full_derivative_v.ptr<Vec5f>(r);
      unsigned char * mask_ptr=0;
      for (int c=0; r<_static_full.cols; ++c, ++mask_ptr, ++ du_ptr, ++dv_ptr ){
	if (*mask_ptr)
	  continue;

	Vec5f& du = *du_ptr;
	Vec5f& dv = *dv_ptr;
	
	if ( fabs(du[1])>depth_derivative_threshold
	     || fabs(dv[1])>depth_derivative_threshold )
	  *mask_ptr=1;
      }
    }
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


  void PDPSolver::linearize() {
    _H.setZero();
    _b.setZero();
    _num_inliers = 0;
    _num_outliers = 0;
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
    _num_inliers=0;
    for (size_t i=0; i<sparse_current_model.size(); ++i) {
      e.setZero();
      J.setZero();
      if (!errorAndJacobian(e, J, sparse_current_model[i])) {
	continue;
      }

      float chi = e.dot(e);

      if(chi > max_error) {
	lambda = sqrt(max_error/chi);
	_chi_outliers += chi;
	_num_outliers++;
      } else {
	_chi_inliers += chi;
	_num_inliers++;
      }
      _error += chi;
      _H += J.transpose() * omega * J * lambda;
      _b += J.transpose() * omega * e * lambda;
    }
    //std::cerr << "chi: " << _error << " num_ inliers: " << _num_inliers << std::endl;
    _error = _chi_inliers;
  }

  void PDPSolver::fetchMeasurementAndDerivatives(Vector5f& measurement,
						Matrix5_2f& J_img,
						const Eigen::Vector2f image_point) {
    using namespace srrg_core;
    
    int row=std::round(image_point.y());
    int col=std::round(image_point.x());
    const Vec5f& dx = _static_full_derivative_u.at<Vec5f>(row,col);
    const Vec5f& dy = _static_full_derivative_v.at<Vec5f>(row,col);
    const Vec5f& val= _static_full.at<Vec5f>(row,col);

    measurement <<
      val[0], val[1], val[2], val[3], val[4];
    J_img <<
      -dx[0], -dy[0],
      -dx[1], -dy[1],
      -dx[2], -dy[2],
      -dx[3], -dy[3],
      -dx[4], -dy[4];

  }
  

  bool PDPSolver::errorAndJacobian(Vector5f& error,
				   Matrix5_6f& jacobian,
				   const srrg_core::RichPoint& full_point) {
    using namespace std;
    // remap the point
    const float intensity=full_point.rgb().norm();
    const Eigen::Vector3f robot_point=_T*full_point.point();
    const Eigen::Vector3f predicted_normal=_T.linear()*full_point.normal();
    
    // if behind or too far, do nothing
    const float z=robot_point.z();
    if (z<_min_depth ||z>_max_depth)
      return false;
    
    // project the point
    const float iz=1.0f/z;
    const Eigen::Vector3f camera_point=_camera_matrix*robot_point;
    const Eigen::Vector2f image_point(camera_point.x()*iz, camera_point.y()*iz);
    const float& row=image_point.y();
    const float& col=image_point.x();
    
    const int u=std::round(row);
    const int v=std::round(col);

    // if outside the image, do nothing
    if (u<0 || u>=_rows,
	v<0 || v>=_cols)
      return false;

      
    // check if the point in the static image is valid
    if (_mask.at<unsigned  char>(u,v))
      return false;

    // compute the rotational part of the pose jacobian, the translation is the identity
    const Eigen::Matrix3f J_pose_R=skew(-robot_point);    
    
    // extract values from hom for readability
    const float iz2=iz*iz;

    /*    
	  // enable this when confident
    // extract the valiues from camera matrix
    const float& fx=_camera_matrix(0,0);
    const float& fy=_camera_matrix(1,1);
    const float& cx=_camera_matrix(0,2);
    const float& cy=_camera_matrix(1,2);


    // computes J_hom*K explicitly to avoid matrix multiplication
    // and stores it in the right part of J_proj
    Matrix2_6f J_proj;
    J_proj.setZero();
    // fill the left  and the right 2x3 blocks of J_proj with J_hom*K
    J_proj(0,0) = J_proj(0,3) = fx*iz;
    J_proj(1,1) = J_proj(1,4) = fy*iz;
    J_proj(0,2) = J_proj(0,5) = cx-camera_point.x()*iz2;
    J_proj(1,2) = J_proj(1,5) = cy-camera_point.y()*iz2;

    // multiply the right 2x3 block of J_proj= J_hom*K*J_pose_R;
    J_proj.block<2,3>(0,0) *= J_pose_R;
 
   */
    
    Matrix2_3f Jpi;
    Jpi <<
      iz, 0, -camera_point.x()*iz2,
      0, iz, -camera_point.y()*iz2;

    Matrix3_6f J_transform;
    J_transform.block<3,3>(0,0).setIdentity();
    J_transform.block<3,3>(0,3)=J_pose_R;

    Matrix2_6f J_proj = Jpi*_camera_matrix*J_transform;
 
    // fetch the image derivatives
    Matrix5_2f image_derivatives;
    Vector5f   measurement;
    fetchMeasurementAndDerivatives(measurement,
				   image_derivatives,
				   image_point);
    
    // subtract the projected value from fetched value to get error
    //cerr << "reference" << error.transpose() << endl;
    Vector5f prediction;
    prediction[0]=intensity;
    prediction[1]=z;
    prediction[2]=predicted_normal[0];
    prediction[3]=predicted_normal[1];
    prediction[4]=predicted_normal[2];

    // HACKME GENTLY
    if (fabs(prediction[1]-measurement[1])>0.2)
      return false;

    //cerr << "prediction" << prediction.transpose() << endl;
    //cerr << "normal" << predicted_normal.transpose() << endl;

    error=prediction-measurement;
    //cerr << "error" << error.transpose() << endl;
    
    // chain rule to get the jacobian 
    jacobian=image_derivatives*J_proj;
  
    // massage the jacobian by subtracting the derivatives of the projected quantities

    // J_depth/dPert -= [0 0 1 <last row of skew>]
    /*
      jacobian.block<1,3>(1,3)-=J_pose_R.row(2);
      jacobian(1,2)-=1;
    */
    jacobian.row(1)+=J_transform.row(2);
    
    
    // J_normal/dPert -= -skew(predicted normal)
    jacobian.block<3,3>(2,3) += skew(-predicted_normal);
    return true;
  }

  void PDPSolver::oneRound(bool keep_outliers) {
    linearize();

    if (_num_inliers<10) {
      _T.setIdentity();
      return;
    }
    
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
