#include "pdp_solver.h"
#include "srrg_types/defs.h"
#include <omp.h>

using namespace std;  // evaffangulo

// profiling at solver level is invasive, getTime takes substantial CPU
// enable this only if you need to measure the time of the jacobian
// #define __PROFILE_JACOBIAN__

namespace srrg_projective_icp {
  using namespace srrg_core;

  
  template <typename T>
  inline bool getSubpixel(T& value,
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

     
    const T& v00 = img.at<T>(y0, x0);
    const T& v01 = img.at<T>(y0, x1);
    const T& v10 = img.at<T>(y1, x0);
    const T& v11 = img.at<T>(y1, x1);

    
    const float dx = image_point.x() - (float)x0;
    const float dy = image_point.y() - (float)y0;
    const float dx1 = 1.f-dx;
    const float dy1 = 1.f-dy;

    value =
      (v00 * dx1 + v01 * dx) * dy1 +
      (v10 * dx1 + v11 * dx) * dy;
    return true;
  }

  PDPSolver::PDPSolver() {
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
    _mask_images_set = false;
    setOmegas(1,1,1);
    _depth_error_threshold=0.25;
    _depth_derivative_threshold = 0.5;
    _normal_derivative_threshold= 0.01;
    _max_chi_threshold=1.;
  }

  void PDPSolver::setFullImage(const Float5Image& full_image) {
    _full_image = full_image;
    _rows = _full_image.rows;
    _cols = _full_image.cols;
    _workspace.resize(_rows,_cols);
  }

  void PDPSolver::setOmegas(const float& intensity,
		 const float& depth,
		 const float& normal) {
    _omega_intensity = intensity;
    _omega_depth = depth;
    _omega_normal = normal;
    _omega_normal_sqrt=std::sqrt(_omega_intensity);
    _omega_depth_sqrt=std::sqrt(_omega_depth);
    _omega_normal_sqrt=std::sqrt(_omega_normal);
  }

  void PDPSolver::initWorkspace() {
    _workspace.fill(WorkspaceEntry());
    for (size_t i=0; i<_cloud.size(); ++i) {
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
      if(_mask_images_set && _mask_image.at<unsigned char>(irow,icol)) {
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

  PDPSolver::MeasurementStatus PDPSolver::errorAndJacobian(int& irow,
							   int& icol,
							   Vector5f& error,
							   Matrix5_6f& jacobian,
							   const PDPSolver::WorkspaceEntry& entry) {
    using namespace std;
    if (entry.index<0)
      return Invalid;
    
    irow = 0;
    icol = 0;
    MeasurementStatus status=Good;
    const float& intensity = entry.intensity;
    const float& z = entry.depth;
    const float iz = 1.0f / z;
    const Eigen::Vector3f& robot_point = entry.point;
    const Eigen::Vector3f& predicted_normal = entry.normal;
    const Eigen::Vector3f& camera_point = entry.camera_point;
    const Eigen::Vector2f& image_point = entry.image_point;
    const float& row = image_point.y();
    const float& col = image_point.x();

    irow = cvRound(row);
    icol = cvRound(col);
  
    Vec5f cv_measurement;
    Vec5f dx;
    Vec5f dy;

    //fetch the image measurement
    bool ok = getSubpixel(cv_measurement, _full_image, image_point);
    if (!ok)
      return Masked;

    Eigen::Map<const Vector5f> measurement(&cv_measurement[0]);

    // in error put the negated fetched value
    error = - measurement;

    // .. and sum the prediction
    error[0] += intensity;
    error[1] += z;
    error[2] += predicted_normal[0];
    error[3] += predicted_normal[1];
    error[4] += predicted_normal[2];

    // if the distance between a point and the corresponding one is
    // too big, we drop
    if (std::pow(error(1), 2) > _depth_error_threshold) 
      return DepthError;

    //fetch the derivatives
    getSubpixel(dx, _derivative_rows, image_point);
    getSubpixel(dy, _derivative_cols, image_point);

    //... with the '-' sign already, they are derivatives of  a subtracted quantity
    Matrix5_2f image_derivatives;  
    image_derivatives <<
      -dx[0], -dy[0],
      -dx[1], -dy[1],
      -dx[2], -dy[2],
      -dx[3], -dy[3],
      -dx[4], -dy[4];

    
    // the following is a outlier rejection
    // rude as a drunken Viking under cocaine

    // if we have a depth jump, the point is not a stable one
    if (image_derivatives.row(1).squaredNorm() > _depth_derivative_threshold)
      return DepthDerivative;

    // if the normal has some funky evolutions, we lower the contribution
    // of the normal derivative part.
    // Normals are unstable on RGBD data
    const float nden = image_derivatives.block<3, 2>(2, 0).squaredNorm();
    if (nden > _normal_derivative_threshold) {
      image_derivatives.block<3, 2>(2, 0) *= sqrt(_normal_derivative_threshold/nden);
      status = NormalDerivative;
    }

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
  
  PDPSolver::MeasurementStatus PDPSolver::errorAndJacobian(int& irow,
				       int& icol,
				       Vector5f& error,
				       Matrix5_6f& jacobian,
				       const RichPoint3D& full_point) {
    using namespace std;

    irow = 0;
    icol = 0;
    MeasurementStatus status=Good;
    // remap the point
    const float intensity =
      full_point.rgb().x(); 
    const Eigen::Vector3f robot_point = _T * full_point.point();
    const Eigen::Vector3f predicted_normal = _T.linear() * full_point.normal();

    // if behind or too far, do nothing
    const float z = robot_point.z();
    if (z < _min_depth || z > _max_depth)
      return DepthOutOfRange;

    // project the point
    const float iz = 1.0f / z;
    const Eigen::Vector3f camera_point = _camera_matrix * robot_point;
    const Eigen::Vector2f image_point(camera_point.x() * iz,
				      camera_point.y() * iz);
    const float& row = image_point.y();
    const float& col = image_point.x();

    irow = cvRound(row);
    icol = cvRound(col);

    if (irow<0 || irow>=_rows-1 || icol<0 || icol>=_cols-1)
      return Outside;
  
    if(_mask_images_set && _mask_image.at<unsigned char>(irow,icol))
      return Masked;
  
    Vec5f cv_measurement;
    Vec5f dx;
    Vec5f dy;

    //fetch the image measurement
    bool ok = getSubpixel(cv_measurement, _full_image, image_point);
    if (!ok)
      return Masked;

    Eigen::Map<const Vector5f> measurement(&cv_measurement[0]);

    // in error put the negated fetched value
    error = - measurement;

    // .. and sum the prediction
    error[0] += intensity;
    error[1] += z;
    error[2] += predicted_normal[0];
    error[3] += predicted_normal[1];
    error[4] += predicted_normal[2];

    // if the distance between a point and the corresponding one is
    // too big, we drop
    if (std::pow(error(1), 2) > _depth_error_threshold) 
      return DepthError;

    //fetch the derivatives
    getSubpixel(dx, _derivative_rows, image_point);
    getSubpixel(dy, _derivative_cols, image_point);

    //... with the '-' sign already, they are derivatives of  a subtracted quantity
    Matrix5_2f image_derivatives;  
    image_derivatives <<
      -dx[0], -dy[0],
      -dx[1], -dy[1],
      -dx[2], -dy[2],
      -dx[3], -dy[3],
      -dx[4], -dy[4];

    
    // the following is a outlier rejection
    // rude as a drunken Viking under cocaine

    // if we have a depth jump, the point is not a stable one
    if (image_derivatives.row(1).squaredNorm() > _depth_derivative_threshold)
      return DepthDerivative;

    // if the normal has some funky evolutions, we lower the contribution
    // of the normal derivative part.
    // Normals are unstable on RGBD data
    const float nden = image_derivatives.block<3, 2>(2, 0).squaredNorm();
    if (nden > _normal_derivative_threshold) {
      image_derivatives.block<3, 2>(2, 0) *= sqrt(_normal_derivative_threshold/nden);
      status = NormalDerivative;
    }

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

  // speed by computing only upper prod part
  inline void sumAAtScaled(Matrix6f& H,
			   const Matrix5_6f& J,
			   const float lambda) {
    const int size=H.rows();
    for (int r=0; r<size; r++)
      for (int c=0; c<size; c++)
	H(r,c)+=J.col(r).dot(J.col(c))*lambda;
  }

  inline void copyUpperPart(Matrix6f& H){
    const int size=H.rows();
    for (int r=0; r<size; r++)
      for (int c=0; c<size; c++)
	H(c,r)=H(r,c);
  }
  
  void PDPSolver::linearize() {
    _time_jacobian=0;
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
    for (int i=0; i<_num_point_states; ++i) _stats[i]=0;
    
    int irow = 0, icol = 0;
    srrg_core::Vec5f vec5one = 1.f;
    srrg_core::Vec5f vec5half = .5f;
    for (const RichPoint3D& rich_point : _cloud) {

#ifdef  __PROFILE_JACOBIAN__
      double t_jacobian=getTime();
#endif //__PROFILE_JACOBIAN__

      MeasurementStatus status=errorAndJacobian(irow, icol, e, J, rich_point);
      _stats[status]++;

#ifdef  __PROFILE_JACOBIAN__
      _time_jacobian+=getTime()-t_jacobian;
#endif //__PROFILE_JACOBIAN__
      
      if (status!=Good && status!=NormalDerivative) {
	continue;
      }
      float chi = e.dot(e);
      if (_generate_error_image) {
	_channel_error_image.at<srrg_core::Vec5f>(irow, icol) =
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
      //sumAAtScaled(_H,J,lambda);
      _b.noalias() += J.transpose() * e * lambda;
    }
    //copyUpperPart(_H);
    
    if (_verbose) {
      std::cerr << "chi2:\t" << _total_error << "\t num_inliers: " << _num_inliers
		<< "\t_cloud_size: " << _cloud.size() << std::endl;
      cerr << "stats: ";
      for (int i=0; i<_num_point_states; ++i)
	cerr << _stats[i] << "\t";
    }
  }

    void PDPSolver::linearizeOcclusions() {
    _time_jacobian=0;
    _H.setZero();
    _b.setZero();
    initWorkspace();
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
	MeasurementStatus status=errorAndJacobian(irow, icol, e, J, entry);
	_point_states[entry.index]=status;
	if (status!=Good && status!=NormalDerivative) {
	  continue;
	}
	float chi = e.dot(e);
	if (_generate_error_image) {
	  _channel_error_image.at<srrg_core::Vec5f>(irow, icol) =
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
	//sumAAtScaled(_H,J,lambda);
	_b.noalias() += J.transpose() * e * lambda;

      }
    }
    
    if (_verbose) {
      std::cerr << "chi2:\t" << _total_error << "\t num_inliers: " << _num_inliers
		<< "\t_cloud_size: " << _cloud.size() << std::endl;
      cerr << "stats: ";
      for (int i=0; i<_num_point_states; ++i)
	cerr << _stats[i] << "\t";
    }
  }

  void PDPSolver::compute() {
    if (_rows == 0 || _cols == 0)
      throw std::runtime_error("You forgot to setup image!");
    if (_rows != _derivative_rows.rows || _cols != _derivative_rows.cols)
      throw std::runtime_error("Mismatch between image size and derivative(rows) image size!");
    if (_rows != _derivative_cols.rows || _cols != _derivative_cols.cols)
      throw std::runtime_error("Mismatch between image size and derivative(cols) image size!");
    if (_camera_matrix == Eigen::Matrix3f::Identity())
      throw std::runtime_error("You forgot to setup camera matrix!");
    if (_max_depth == 0.f || _min_depth == 0.f)
      throw std::runtime_error("You forgot to setup min&max depth!");
    if (_damping == 0.f)
      std::cerr
        << "You leave the damping to 0.f by default\nMay the force be with you";

    
    _time_linearize = getTime();
    linearizeOcclusions();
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
}
