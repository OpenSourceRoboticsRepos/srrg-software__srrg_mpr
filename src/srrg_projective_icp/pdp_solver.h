#pragma once

#include <srrg_types/cloud_3d.h>
#include <srrg_nicp/base_solver.h>

#include "srrg_projective_icp/pdp_defs.h"
#include "srrg_projective_icp/pdp_projector.h"

namespace srrg_projective_icp {


typedef Eigen::Matrix<float, 3, 6> Matrix3_6f;
typedef Eigen::Matrix<float, 2, 6> Matrix2_6f;
typedef Eigen::Matrix<float, 2, 3> Matrix2_3f;
typedef Eigen::Matrix<float, 5, 2> Matrix5_2f;
typedef Eigen::Matrix<float, 5, 6> Matrix5_6f;
typedef Eigen::Matrix<float, 7, 6> Matrix7_6f;
typedef Eigen::Matrix<float, 7, 2> Matrix7_2f;
  
typedef Eigen::Matrix<float, 6, 1> Vector6f;
typedef Eigen::Matrix<float, 5, 1> Vector5f;
typedef Eigen::Matrix<float, 7, 1> Vector7f;


class PDPSolver : public srrg_nicp::BaseSolver {
  using Cloud = srrg_core::Cloud3D;

  enum class Target { MOVING, STATIC };

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  //! ctor
  explicit PDPSolver(bool show_images = false);

  void setProjector(const PDPProjector* projector);
  
  void setMovingModel(const Cloud *cloud) override;
  void setStaticModel(const Cloud *cloud) override;

  inline float kernelThreshold() const { return _kernel_thereshold; }

  inline void setKernelThreshold(float kernel_threshold) {
    _kernel_thereshold = kernel_threshold;
  }

  //! chi square of the "good" points
  const float chiInliers() const { return _chi_inliers; }

  //! chi square of the "bad" points
  const float chiOutliers() const { return _chi_outliers; }

  //! number of inliers (an inlier is a point whose error is below kernel
  //! threshold)
  const int numInliers() const { return _num_inliers; }

  //! number of inliers (an inlier is a point whose error is below kernel
  //! threshold)
  const int numOutliers() const { return _num_outliers; }

  void oneRound(bool keep_outliers = false) override;

  inline FloatImage &ref_depth() { return _moving_depth; }
  inline FloatImage &curr_depth() { return _static_depth; }

  inline IntImage &ref_indices() { return _moving_indices; }
  inline IntImage &curr_indices() { return _static_indices; }

  
  //! computes the interpolated prediction and derivatives
  //! in the "fixed" image
  //! at the evaluation coordinated image_point
  //! @param measurement: the prediction (intensity, depth, normal)'
  //! @param derivatives: the 5x2 derivative matrix of the error 
  //! @param image_point: u,v coordinates of point in image 
  //! @returns true on success 
  bool fetchMeasurementAndDerivatives(Vector5f& measurement,
				      Matrix5_2f& derivatives,
				      const Eigen::Vector2f& image_point) const;


  bool fetchFatMeasurementAndDerivatives(Vector7f& measurement,
					 Matrix7_2f& J_img,
					 const Eigen::Vector2f& image_point) const;

  bool errorAndJacobian(Vector5f& error,
			Matrix5_6f& jacobian,
			const srrg_core::RichPoint3D& full_point);

  bool fatErrorAndJacobian(Vector7f& error,
			   Matrix7_6f& jacobian,
			   const srrg_core::RichPoint3D& full_point);

  
  double _time_fetch;
  double _time_prepare;
  double _time_pixelpick;
  double _time_math;

protected:
  using EigenNormalMat =
      Eigen::Matrix<Eigen::Vector3f, Eigen::Dynamic, Eigen::Dynamic>;

    
  void updateFatProjectionAndDerivatives();
  
  void updateProjections(Target which_cloud);

  bool errorAndJacobian(Vector5f &error, Matrix5_6f &jacobian, int u, int v);

  void linearize();

  void rectum();

  void fatRectum();
  
  void computeStaticSobels();

  void computeCvImages(Target target,
                       const IntImage &indices,
                       const Cloud &cloud);

  void showProjectionDifference() const;

  void showImages(Target target) const;

  EigenNormalMat CvToEigen(const Float3Image &input) const;

  const PDPProjector* _projector_ptr;

  bool _sobels_computed = false;
  float _kernel_thereshold = 1000.0f;  //< threshold for the kernel

  int _num_inliers = 0;
  int _min_num_inliers = 0;

  FloatImage _moving_depth;
  FloatImage _moving_gray_image;
  Float3Image _moving_cv_normals;
  IntImage _moving_indices;

  FloatImage _static_depth;
  FloatImage _static_gray_image;
  Float3Image _static_cv_normals;
  IntImage _static_indices;

  EigenNormalMat _static_normals;
  EigenNormalMat _static_normal_sobel_u;
  EigenNormalMat _static_normal_sobel_v;

  FloatImage _color_sobel_v;
  FloatImage _color_sobel_u;

  FloatImage _d_sobel_v;
  FloatImage _d_sobel_u;

  Float3Image _normal_sobel_u;
  Float3Image _normal_sobel_v;

  float _chi_inliers = 0.0f;
  float _chi_outliers = 0.0f;

  Eigen::Matrix3f _camera_matrix = Eigen::Matrix3f::Zero();

  bool _show_images = true;
  bool _converge_faster = true;

  // 19/05/17 tests (from Rome)
  Cloud sparse_current_model;
  srrg_core::Float5Image _static_full;

  UnsignedCharImage _mask;
  
  srrg_core::Float5Image
    _static_full_derivative_u,
    _static_full_derivative_v;

  srrg_core::Float7Image
  _static_fat,
    _static_fat_derivative_u,
    _static_fat_derivative_v;

  int _num_outliers;
  float _min_depth, _max_depth;
  float _rows, _cols;

  template <typename T>
  bool getSubpixel(T& value,
		   const cv::Mat& img,
		   const Eigen::Vector2f& image_point) const {
 
    if (image_point.x()<0)
      return false;

    if (image_point.y()<0)
      return false;

    /* this makes a rude pixel fetch */
    /*
    int c=cvRound(image_point.x());
    int r=cvRound(image_point.y());
    if (c >= img.cols )
      return false;
    if (r>=img.rows )
      return false;
    
    value = img.at< T >(r,c);
    return true;

    */
    
    int x0 = image_point.x();
    int x1 = x0+1;

    if (x1>=img.cols)
      return false;
 
    int y0 = image_point.y();
    int y1 = y0+1;
    if (y1>=img.rows)
      return false;

    float dx = image_point.x() - (float)x0;
    float dy = image_point.y() - (float)y0;
    

    if (_mask.at<unsigned char>(x0,y0))
      return false;
    if (_mask.at<unsigned char>(x0,y1))
      return false;
    if (_mask.at<unsigned char>(x1,y0))
      return false;
    if (_mask.at<unsigned char>(x1,y1))
      return false;

    const T& v00=img.at< T > (y0,x0);
    const T& v01=img.at< T > (y0,x1);
    const T& v10=img.at< T > (y1,x0);
    const T& v11=img.at< T > (y1,x1);

    value=
      ( v00*(1.f-dx) + v01 * dx) * (1.f -dy) +
      ( v10*(1.f-dx) + v11 * dx) *  dy;
    return true;
    
  }

  
};


}
