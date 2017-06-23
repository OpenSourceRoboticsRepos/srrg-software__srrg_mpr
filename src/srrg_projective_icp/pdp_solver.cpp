#include "pdp_solver.h"

#include "srrg_system_utils/system_utils.h"
#include <Eigen/Cholesky>
#include <iostream>
#include <opencv2/core/eigen.hpp>
#include <vector>
#include <iostream>

namespace srrg_projective_icp {
  using namespace srrg_core;
  using namespace std; // evaffanculo
  
  PDPSolver::PDPSolver(bool show_images)
    : _show_images(show_images) {
    _projector_ptr=0;
    _damping = 100.f;
  }
  void PDPSolver::setProjector(const PDPProjector *projector) { 
    _projector_ptr=projector;
    _cols=_projector_ptr->imageCols();
    _rows=_projector_ptr->imageRows();
    _min_depth=_projector_ptr->minDistance();
    _max_depth=_projector_ptr->maxDistance();
    _camera_matrix=_projector_ptr->K();
  }

  void PDPSolver::setMovingModel(const Cloud3D* cloud) {
    sparse_current_model=*cloud;
    BaseSolver::setMovingModel(&sparse_current_model);
  }

  void PDPSolver::setStaticModel(const Cloud3D* cloud) {
    BaseSolver::setStaticModel(cloud);
  }

    bool PDPSolver::fetchMeasurementAndDerivatives(Vector5f& measurement,
						Matrix5_2f& J_img,
						const Eigen::Vector2f& image_point) const  {
    using namespace srrg_core;
    
    if (image_point.x()!=image_point.x())
      return false;
    
    if (image_point.y()!=image_point.y())
      return false;

    
    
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

    
    measurement <<
      val[0], val[1], val[2], val[3], val[4];

    float norm=measurement.block<1,3>(2,0).norm();
    if (norm<0.7)
      return false;

    //measurement.block<1,3>(2,0).normalize();
    
    Vec5f dx;
    if (! getSubpixel(dx, _static_full_derivative_u, image_point))
      return false;

    Vec5f dy;
    if (! getSubpixel(dy, _static_full_derivative_v, image_point))
      return false;
	
    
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
				   const srrg_core::RichPoint3D& full_point) {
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
    

    
    double this_time_fetch=getTime();
    // fetch the image derivatives
    Matrix5_2f image_derivatives;
    Vector5f   measurement;
    bool good_fetch=fetchMeasurementAndDerivatives(measurement,
						   image_derivatives,
						   image_point);
    
    this_time_fetch=getTime()-this_time_fetch;
    _time_fetch+=this_time_fetch;
    if (! good_fetch)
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
    
    // subtract the projected value from fetched value to get error
    //cerr << "reference" << error.transpose() << endl;
    Vector5f prediction;
    prediction[0]=intensity;
    prediction[1]=z;
    prediction[2]=predicted_normal[0];
    prediction[3]=predicted_normal[1];
    prediction[4]=predicted_normal[2];

    error=prediction-measurement;

    // chain rule to get the jacobian 
    jacobian=image_derivatives*J_proj;
  
    // massage the jacobian by subtracting the derivatives of the projected quantities

    // J_depth/dPert += [0 0 1 <last row of skew>]
    /*
      jacobian.block<1,3>(1,3)+=J_pose_R.row(2);
      jacobian(1,2)+=1;
    */
    jacobian.block<1,3>(1,3)+=J_pose_R.row(2);
    jacobian(1,2)+=1;
    
    
    // J_normal/dPert -= -skew(predicted normal)
    jacobian.block<3,3>(2,3) += skew(-predicted_normal);

    return true;
  }

  
  void PDPSolver::linearize() {
    _time_math=getTime();
    _time_fetch=0;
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
      _H.noalias() += J.transpose() * /*omega * */ J * lambda;
      _b.noalias() += J.transpose() * /*omega * */ e * lambda;
    }
    _time_math=getTime()-_time_math;
    _error = _chi_inliers;
  }
  

  void PDPSolver::oneRound(bool keep_outliers) {
    using namespace std;
    cerr << __PRETTY_FUNCTION__ << endl;

    linearize();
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
