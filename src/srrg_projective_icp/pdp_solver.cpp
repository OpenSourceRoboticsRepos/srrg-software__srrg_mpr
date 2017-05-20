#include "pdp_solver.h"

#include <Eigen/Cholesky>
#include <iostream>
#include <opencv2/core/eigen.hpp>
#include <vector>
#include <iostream>

namespace srrg_projective_icp {
  using namespace srrg_core_map;
  using namespace srrg_core;
  using namespace std; // evaffanculo
  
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
    _camera_matrix=_projector_ptr->K();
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

      _mask.create(_static_full.rows, _static_full.cols);
      _mask=0;

      for (int r=0; r<_static_full.rows; ++r) {
	srrg_core::Vec5f* datum_ptr=_static_full.ptr<srrg_core::Vec5f>(r);
	unsigned char* mask_ptr=_mask.ptr<unsigned char>(r);
	int* indices_ptr=_static_indices.ptr<int>(r);
	for (int c=0; c<_static_full.cols; ++c,  ++datum_ptr, ++mask_ptr, ++indices_ptr) {
	  const Vec5f& datum=*datum_ptr;
	  const int index=*indices_ptr;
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

    float depth_derivative_threshold=.1;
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

  bool PDPSolver:: getSubpixel(Vec5f& value,
			       const Float5Image& img,
			       const Eigen::Vector2f& image_point) const {
 
    int x = (int)image_point.x();
    int y = (int)image_point.y();

    int x0 = cv::borderInterpolate(x,   img.cols, cv::BORDER_REFLECT_101);
    int x1 = cv::borderInterpolate(x+1, img.cols, cv::BORDER_REFLECT_101);
    int y0 = cv::borderInterpolate(y,   img.rows, cv::BORDER_REFLECT_101);
    int y1 = cv::borderInterpolate(y+1, img.rows, cv::BORDER_REFLECT_101);

    float dx = image_point.x() - (float)x;
    float dy = image_point.y() - (float)y;
    

    if (_mask.at<unsigned char>(x0,y0))
      return false;
    if (_mask.at<unsigned char>(x0,y1))
      return false;
    if (_mask.at<unsigned char>(x1,y0))
      return false;
    if (_mask.at<unsigned char>(x1,y1))
      return false;

    const Vec5f& v00=img.at<Vec5f>(y0,x0);
    const Vec5f& v01=img.at<Vec5f>(y0,x1);
    const Vec5f& v10=img.at<Vec5f>(y1,x0);
    const Vec5f& v11=img.at<Vec5f>(y1,x1);

    value=
      ( v00*(1.f-dx) + v01 * dx) * (1.f -dy) +
      ( v10*(1.f-dy) + v11 * dx) *  dy;
    return true;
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

    Matrix6f Jone;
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
    jacobian.row(0) += Jone.row(0);
    jacobian.block<3,6>(2,0)+=Jone.block<3,6>(3, 0);

    return true;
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
    for (int r = 0; r < _static_full.rows; ++r) {
      for (int c = 0; c < _static_full.cols; ++c) {
	e.setZero();
	J.setZero();

	if (!errorAndJacobian(e, J, r, c)) { continue; }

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
	_chi_inliers += chi;
	_H += J.transpose() * omega * J * lambda;
	_b += J.transpose() * omega * e * lambda;
      }
    }
    //std::cerr << "chi: " << _error << " num_ inliers: " << _num_inliers << std::endl;
    _error = _chi_inliers;
  }

  void PDPSolver::rectum() {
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

  bool PDPSolver::fetchMeasurementAndDerivatives(Vector5f& measurement,
						Matrix5_2f& J_img,
						const Eigen::Vector2f& image_point) const  {
    using namespace srrg_core;
    
    /*
    int row=std::round(image_point.y());
    int col=std::round(image_point.x());
    const Vec5f& dx = _static_full_derivative_u.at<Vec5f>(row,col);
    const Vec5f& dy = _static_full_derivative_v.at<Vec5f>(row,col);
    const Vec5f& val= _static_full.at<Vec5f>(row,col);
    */
    Vec5f val;
    if (! getSubpixel(val, _static_full, image_point))
      return false;

    Vec5f dx;
    if (! getSubpixel(dx, _static_full_derivative_u, image_point))
      return false;

    Vec5f dy;
    if (! getSubpixel(dy, _static_full_derivative_v, image_point))
      return false;
	
    
    measurement <<
      val[0], val[1], val[2], val[3], val[4];
    J_img <<
      -dx[0], -dy[0],
      -dx[1], -dy[1],
      -dx[2], -dy[2],
      -dx[3], -dy[3],
      -dx[4], -dy[4];
    
    return true;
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
    if (u<0 || u>=_rows ||
	v<0 || v>=_cols)
      return false;

      
    // check if the point in the static image is valid

    if (_mask.at<unsigned  char>(u,v))
      return false;
      
 
    // compute the rotational part of the pose jacobian, the translation is the identity
    const Eigen::Matrix3f J_pose_R=skew(-robot_point);    
    
    // extract values from hom for readability
    const float iz2=iz*iz;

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
    J_proj(0,2) = J_proj(0,5) = cx*iz-camera_point.x()*iz2;
    J_proj(1,2) = J_proj(1,5) = cy*iz-camera_point.y()*iz2;

    // multiply the right 2x3 block of J_proj= J_hom*K*J_pose_R;
    J_proj.block<2,3>(0,3) *= J_pose_R;
    /*
       
    Matrix2_3f Jpi;
    Jpi <<
      iz, 0, -camera_point.x()*iz2,
      0, iz, -camera_point.y()*iz2;

    

    Matrix3_6f J_transform;
    J_transform.block<3,3>(0,0).setIdentity();
    J_transform.block<3,3>(0,3)=J_pose_R;

    Matrix2_6f J_proj2 = Jpi*_camera_matrix*J_transform;

    cerr << "XXX" << endl;
    cerr << Jpi*_camera_matrix << endl;
    cerr << J_proj2 << endl << J_proj << endl;
    */
 
    // fetch the image derivatives
    Matrix5_2f image_derivatives;
    Vector5f   measurement;
    if (! fetchMeasurementAndDerivatives(measurement,
					 image_derivatives,
					 image_point))
      return false;
    
    // subtract the projected value from fetched value to get error
    //cerr << "reference" << error.transpose() << endl;
    Vector5f prediction;
    prediction[0]=intensity;
    prediction[1]=z;
    prediction[2]=predicted_normal[0];
    prediction[3]=predicted_normal[1];
    prediction[4]=predicted_normal[2];

    // HACKME GENTLY
    if (fabs(prediction[1]-measurement[1])>1)
      prediction[1]=measurement[1]=0;
    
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
    jacobian.block<1,3>(1,3)+=J_pose_R.row(2);
    jacobian(1,2)+=1;
    
    
    // J_normal/dPert -= -skew(predicted normal)
    jacobian.block<3,3>(2,3) += skew(-predicted_normal);
    return true;
  }

  void PDPSolver::oneRound(bool keep_outliers) {
    //updateProjections(Target::MOVING);
    //linearize();

    rectum();
    int min_num_inliers=10;
    
    if (_num_inliers<min_num_inliers) {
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
