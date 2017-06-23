#include "minimal_solver.h"
#include "srrg_types/defs.h"
#include <omp.h>

using namespace std;  // evaffangulo

//#define _GO_PARALLEL_
namespace srrg_projective_icp {
  using namespace srrg_core;
  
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
    _mask_images_set = false;
    setOmegas(1,1,1);
    _depth_error_threshold=0.25;
    _depth_derivative_threshold = 0.5;
    _normal_derivative_threshold= 0.01;
    _max_chi_threshold=1;
  }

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

  MinimalSolver::MeasurementStatus MinimalSolver::errorAndJacobian(int& irow,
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
      full_point.rgb().x(); /*pointRgb2Gray(full_point.rgb());*/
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

    bool ok = getSubpixel(cv_measurement, _full_image, image_point);
    if (!ok)
      return Masked;

    getSubpixel(dx, _derivative_rows, image_point);
    getSubpixel(dy, _derivative_cols, image_point);

    /*
    // fetch the image measurement and derivatives
    const Vec5f& cv_measurement = _full_image.at<Vec5f>(irow, icol);
    if (cv_measurement[1] < _min_depth) return false;
    const Vec5f& dx = _derivative_rows.at<Vec5f>(irow, icol);
    const Vec5f& dy = _derivative_cols.at<Vec5f>(irow, icol);
    */

    Eigen::Map<const Vector5f> measurement(&cv_measurement[0]);

    // in error put the negated fetched value
    error = - measurement;

    // .. and sum the prediction
    error[0] += intensity;
    error[1] += z;
    error[2] += predicted_normal[0];
    error[3] += predicted_normal[1];
    error[4] += predicted_normal[2];

    // with the '-' sign already, they are derivatives of  a subtracted quantity
    Matrix5_2f image_derivatives;  
    image_derivatives <<
      -dx[0], -dy[0],
      -dx[1], -dy[1],
      -dx[2], -dy[2],
      -dx[3], -dy[3],
      -dx[4], -dy[4];

    
    /********* Giorgio: HACK BEGIN  *********/ 
    // the following is a outlier rejection
    // rude as a drunken Viking under cocaine

    // if we have a depth jump, the point is not a stable one
    if (image_derivatives.row(1).squaredNorm() > _depth_derivative_threshold)
      return DepthDerivative;

    // if the distance between a point and the corresponding one is
    // too big, we drop
    if (std::pow(error(1), 2) > _depth_error_threshold) 
      return DepthError;

    // if the normal has some funky evolutions, we lower the contribution
    // of the normal derivative part.
    // Normals are unstable on RGBD data
    bool clear_normal_component = false;
    const float nden = image_derivatives.block<3, 2>(2, 0).squaredNorm();
    if (nden > _normal_derivative_threshold) {
      image_derivatives.block<3, 2>(2, 0) *= sqrt(_normal_derivative_threshold/nden);
      status = NormalDerivative;
    }
    
    /********* Giorgio: HACK END  *********/ 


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
    Matrix2_6f J_proj;
    J_proj.setZero();
    // fill the left  and the right 2x3 blocks of J_proj with J_hom*K
    J_proj(0, 0) = J_proj(0, 3) = fx * iz;
    J_proj(0, 2) = J_proj(0, 5) = cx * iz - camera_point.x() * iz2;
    J_proj(1, 1) = J_proj(1, 4) = fy * iz;
    J_proj(1, 2) = J_proj(1, 5) = cy * iz - camera_point.y() * iz2;

    // multiply the right 2x3 block of J_proj= J_hom*K*J_pose_R;
    J_proj.block<2, 3>(0, 3) *= J_pose_R;

    // cerr << "reference" << error.transpose() << endl;

    // Omega is diagonal thing
    // to avoid multiplications 
    // --  multiplications are shitty costy. I kicked out 30 ms out of 90
    // -- shit
    // we prescale the image derivatives by the omega diagonal values
    image_derivatives.row(0) *= _omega_intensity_sqrt;
    image_derivatives.row(1) *= _omega_depth_sqrt;
    image_derivatives.block<3,2>(2,0) *= _omega_normal_sqrt;

    // we do the same for the error
    error(0)*=_omega_intensity_sqrt;
    error(1)*=_omega_depth_sqrt;
    error.block<3,1>(2,0)*=_omega_normal_sqrt;
    
    // chain rule to get the jacobian
    jacobian = image_derivatives * J_proj;

    // massage the jacobian by subtracting the derivatives of the projected
    // quantities
    jacobian.block<1, 3>(1, 3) += J_pose_R.row(2);
    jacobian(1, 2) += 1;

    // J_normal/dPert -= -skew(predicted normal)
    jacobian.block<3, 3>(2, 3) += skew((const Eigen::Vector3f) -predicted_normal);


    
    return status;
    
  }

  void MinimalSolver::linearize(Matrix6f& H,
				Vector6f& b,
				float& total_error,
				int& num_inliers,
				size_t min_index,
				size_t max_index) {
    if (_generate_error_image) {
      _channel_error_image.create(_rows, _cols);
      _channel_error_image = 0.f;
      _error_image.create(_rows,_cols);
      _error_image=0.f;
    }


    total_error=0;
    num_inliers=0;

    H.setZero();
    b.setZero();
    _total_error = 0;
    float lambda = 1;
    Vector5f e;
    Matrix5_6f J;
    num_inliers = 0;
    total_error = 0;
    for (int i=0; i<7; ++i) _stats[i]=0;
    
    int irow = 0, icol = 0;
    srrg_core::Vec5f vec5one = 1.f;
    srrg_core::Vec5f vec5half = .5f;
    for (size_t i = min_index; i < max_index; ++i) {
      e.setZero();
      J.setZero();
      MeasurementStatus status=errorAndJacobian(irow, icol, e, J, _cloud[i]);
      _stats[status]++;
      
      if (status!=Good && status!=NormalDerivative) {
	continue;
      }
      float chi = e.transpose() * e;
      if (_generate_error_image) {
	_channel_error_image.at<srrg_core::Vec5f>(irow, icol) =
          srrg_core::Vec5f(e(0), e(1), e(2), e(3), e(4));
      }

      if (chi > _max_chi_threshold) {
	lambda = sqrt(_max_chi_threshold / chi);
      } else {
	num_inliers++;
	if (_generate_error_image) {
	  _error_image.at<float>(irow, icol) = chi;
	}
      }
      total_error += chi;
      H.noalias() += J.transpose() * J * lambda;
      b.noalias() += J.transpose() * e * lambda;
    }
    if (_verbose) {
      std::cerr << "chi2:\t" << total_error << "\t num_inliers: " << num_inliers
		<< "\t_cloud_size: " << _cloud.size() << std::endl;
      cerr << "stats: ";
      for (int i=0; i<7; ++i)
	cerr << _stats[i] << "\t";
    }

  }

  void MinimalSolver::linearize() {
    _H.setZero();
    _b.setZero();
    size_t num_points = _cloud.size();
    linearize(_H, _b, _total_error, _num_inliers, 0, num_points);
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

    
    // std::cerr << std::endl << _H << std::endl;
    // std::cerr << std::endl << _b.transpose() << std::endl;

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
