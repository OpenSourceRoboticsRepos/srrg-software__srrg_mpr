#include "pdp_solver.h"
#include "srrg_types/defs.h"
#include "pdp_utils.h"

using namespace std;  // evaffangulo

// profiling at solver level is invasive, getTime takes substantial CPU
// enable this only if you need to measure the time of the jacobian
// #define __PROFILE_JACOBIAN__

namespace srrg_projective_icp {
  using namespace srrg_core;

  PDPSolver::PDPSolver() {
    _T = Eigen::Isometry3f::Identity();
    _camera_matrix = Eigen::Matrix3f::Identity();
    _H = Matrix6f::Identity();
    _b = Vector6f::Zero();
    _rows = 0;
    _cols = 0;
    _max_depth = 0.f;  
    _min_depth = 0.f;
    _damping = 0.f;
    _verbose = false;
    _generate_error_image = false;
    setOmegas(1,1,1);
    _depth_error_threshold=0.25;
    _max_chi_threshold=1.;
  }

  void PDPSolver::setPyramidLevel(const PDPPyramidLevel& level) {
    _level_ptr= &level;
    _rows = _level_ptr->rows;
    _cols = _level_ptr->cols;
    _camera_matrix = _level_ptr->camera_matrix; 
    _workspace.resize(_rows,_cols);
  }

  void PDPSolver::setOmegas(const float& intensity,
			    const float& depth,
			    const float& normal) {
    _omega_intensity = intensity;
    _omega_depth = depth;
    _omega_normal = normal;
    _omega_intensity_sqrt=std::sqrt(_omega_intensity);
    _omega_depth_sqrt=std::sqrt(_omega_depth);
    _omega_normal_sqrt=std::sqrt(_omega_normal);
  }


  void PDPSolver::computeProjections() {
    _workspace.fill(WorkspaceEntry());
    for (size_t i=0; i<_cloud.size(); ++i) {
      _point_errors[i]=0;
      const RichPoint3D& full_point=_cloud[i];
      const float intensity = full_point.rgb().x(); 
      const Eigen::Vector3f transformed_point = _T * full_point.point();

      // if behind or too far, do nothing
      const float z = transformed_point.z();
      if (z < _min_depth || z > _max_depth){
	_point_states[i]=DepthOutOfRange;
	continue;
      }

      // project the point
      const float iz = 1.0f / z;
      const Eigen::Vector3f camera_point = _camera_matrix * transformed_point;
      const Eigen::Vector2f image_point(camera_point.x() * iz,
					camera_point.y() * iz);

      int irow = cvRound(image_point.y());
      int icol = cvRound(image_point.x());

      if (! _workspace.inside(irow, icol) ) {
       	_point_states[i]=Outside;
	continue;
      }

      // check if masked
      if(!_level_ptr->mask.empty() && _level_ptr->mask.at<unsigned char>(irow,icol)) {
       	_point_states[i]=Masked;
	continue;
      }

      WorkspaceEntry& entry=_workspace(irow,icol);

      if (entry.depth>z){
	if(entry.index > -1){
	  _point_states[entry.index] = Occluded;
	}
	entry.index=i;
	entry.point=transformed_point;
	entry.normal=_T.linear() * full_point.normal();
	entry.camera_point = camera_point;
	entry.image_point = image_point;
	entry.intensity=intensity;
	entry.depth=z;
	_point_states[i]=Good;
      } else {
	_point_states[i]=Occluded;
      }
    }
  }

  void PDPSolver::updateStats() {
    for (int i=0; i<_num_point_states; ++i)
      _point_states_stats[i]=0;
    
    for (size_t i=0; i<_point_states.size(); ++i){
      ++_point_states_stats[_point_states[i]];
    }
  }
  
  PDPSolver::PointStatus PDPSolver::errorAndJacobian(Vector5f& error,
						     Matrix5_6f& jacobian,
						     const WorkspaceEntry& entry) {
    using namespace std;
   
    PointStatus status=Good;
    const float& intensity = entry.intensity;
    const float& z = entry.depth;
    const float iz = 1.0f / z;
    const Eigen::Vector3f& robot_point = entry.point;
    const Eigen::Vector3f& predicted_normal = entry.normal;
    const Eigen::Vector3f& camera_point = entry.camera_point;
    const Eigen::Vector2f& image_point = entry.image_point;
    const float& row = image_point.y();
    const float& col = image_point.x();
  
    
    Vector5f measurement;
    Matrix5_2f image_derivatives;
    bool ok = _level_ptr->getSubPixel(measurement, image_derivatives, image_point);
    if (! ok)
      return Masked;

    // in error put the difference between prediction and measurement
    error = entry.prediction() - measurement;
    
    // if the distance between a point and the corresponding one is
    // too big, we drop
    if (std::pow(error(1), 2) > _depth_error_threshold) 
      return DepthError;

    //... with the '-' sign already, they are derivatives of  a subtracted quantity
    image_derivatives  = -image_derivatives;
    
    // compute the rotational part of the pose jacobian, the translation is the
    // identity
    const Eigen::Matrix3f J_pose_R = skew((const Eigen::Vector3f) -robot_point);

    // extract values from hom for readability
    const float iz2 = iz * iz;

    // extract the valiues from camera matrix
    const float& fx = _camera_matrix(0, 0);
    const float& fy = _camera_matrix(1, 1);
    const float& cx = _camera_matrix(0, 2);
    const float& cy = _camera_matrix(1, 2);

    // computes J_hom*K explicitly to avoid matrix multiplication
    // and stores it in the right part of J_proj
    Matrix2_6f J_proj=Matrix2_6f::Zero();
    // fill the left  and the right 2x3 blocks of J_proj with J_hom*K
    J_proj(0, 0) = J_proj(0, 3) = fx * iz;
    J_proj(0, 2) = J_proj(0, 5) = cx * iz - camera_point.x() * iz2;
    J_proj(1, 1) = J_proj(1, 4) = fy * iz;
    J_proj(1, 2) = J_proj(1, 5) = cy * iz - camera_point.y() * iz2;

    // multiply the right 2x3 block of J_proj= J_hom*K*J_pose_R;
    J_proj.block<2, 3>(0, 3) *= J_pose_R;

    
    // chain rule to get the jacobian
    jacobian = image_derivatives * J_proj;

    // massage the jacobian by subtracting the derivatives of the projected
    // quantities
    jacobian.block<1, 3>(1, 3) += J_pose_R.row(2);
    jacobian(1, 2) += 1;

    // J_normal/dPert += skew(-predicted normal)
    jacobian.block<3, 3>(2, 3) += skew((const Eigen::Vector3f) -predicted_normal);

    // Omega is diagonal matrix
    // to avoid multiplications we premultiply the rows of J by sqrt of diag elements
    jacobian.row(0) *= _omega_intensity_sqrt;
    jacobian.row(1) *= _omega_depth_sqrt;
    jacobian.block<3,2>(2,0) *= _omega_normal_sqrt;

    // we do the same for the error
    error(0)*=_omega_intensity_sqrt;
    error(1)*=_omega_depth_sqrt;
    error.block<3,1>(2,0)*=_omega_normal_sqrt;
    return status;
    
  }

  inline void computeAAt(Matrix6f& dest, const Matrix5_6f& src, float lambda) {
    for (int c=0; c<6; ++c)
      for (int r=0; r<=c; ++r)
	dest(r,c)+=src.col(r).dot(src.col(c))*lambda;
  }

  inline void copyLowerTriangleUp(Matrix6f& A) {
    for (int c=0; c<6; ++c)
      for (int r=0; r<c; ++r)
	A(c,r)=A(r,c);
  }

  void PDPSolver::linearize() {
    _H.setZero();
    _b.setZero();
    size_t num_points = _cloud.size();
    if (_generate_error_image) {
      _channel_error_image.create(_rows, _cols);
      _channel_error_image = 0.f;
      _error_image.create(_rows,_cols);
      _error_image=0.f;
    }

    _total_error=0;
    _num_inliers=0;
    float lambda = 1;
    Vector5f e;
    Matrix5_6f J;
    int irow = 0, icol = 0;
    srrg_core::Vec5f vec5one = 1.f;
    srrg_core::Vec5f vec5half = .5f;
    for (int r=0; r<_workspace.rows(); ++r){
      const WorkspaceEntry* entry_ptr=_workspace.rowPtr(r);
      for (int c=0; c<_workspace.cols(); ++c, ++entry_ptr) {
	const WorkspaceEntry& entry=*entry_ptr;
	if (entry.index<0)
	  continue;
	PointStatus status=errorAndJacobian(e, J, entry);
	_point_states[entry.index]=status;
	if (status!=Good) {
	  continue;
	}
	float chi = e.dot(e);
	_point_errors[entry.index]=chi;
	
	if (_generate_error_image) {
	  _channel_error_image.at<srrg_core::Vec5f>(r,c) =
	    srrg_core::Vec5f(e(0), e(1), e(2), e(3), e(4));
	}

	if (chi > _max_chi_threshold) {
	  lambda = sqrt(_max_chi_threshold / chi);
	} else {
	  _num_inliers++;
	  if (_generate_error_image) {
	    _error_image.at<float>(irow, icol) = chi;
	  }
	}
	_total_error += chi;

	_H.noalias() += J.transpose() * J * lambda;
	//computeAAt(_H,J,lambda);
	_b.noalias() += J.transpose() * e * lambda;
      }
      
    }
    copyLowerTriangleUp(_H);
    
    if (_verbose) {
      std::cerr << "chi2:\t" << _total_error << "\t num_inliers: " << _num_inliers
		<< "\t_cloud_size: " << _cloud.size() << std::endl;
      cerr << "stats: ";
      for (int i=0; i<_num_point_states; ++i)
	cerr << _point_states_stats[i] << "\t";
    }
  }

  void PDPSolver::compute() {
    checkCompute();
    _time_projections = getTime();
    computeProjections();
    _time_projections = getTime() - _time_projections;
    
    _time_linearize = getTime();
    linearize();
    _time_linearize = getTime() - _time_linearize;
    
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

  void PDPSolver::checkCompute(){
    if ( _rows == 0 || _cols == 0)
      throw std::runtime_error("You forgot to setup image!");
    if (_max_depth == 0.f || _min_depth == 0.f)
      throw std::runtime_error("You forgot to setup min&max depth!");
    if (_damping == 0.f)
      std::cerr
        << "You leave the damping to 0.f by default\nMay the force be with you";
  }
}
