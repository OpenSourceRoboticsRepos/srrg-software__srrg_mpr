#pragma once
#include "srrg_types/defs.h"
#include "srrg_types/cloud_3d.h"

namespace srrg_projective_icp {
  using namespace srrg_core;

  
  // template <typename T>
  // inline bool getSubpixel(T& value,
  // 			  const cv::Mat& img,
  // 			  const Eigen::Vector2f& image_point) {
  //   if (image_point.x() < 0) return false;

  //   if (image_point.y() < 0) return false;

  //   int x0 = image_point.x();
  //   int x1 = x0 + 1;

  //   if (x1 >= img.cols) return false;

  //   int y0 = image_point.y();
  //   int y1 = y0 + 1;
  //   if (y1 >= img.rows) return false;

     
  //   const T& v00 = img.at<T>(y0, x0);
  //   const T& v01 = img.at<T>(y0, x1);
  //   const T& v10 = img.at<T>(y1, x0);
  //   const T& v11 = img.at<T>(y1, x1);

    
  //   const float dx = image_point.x() - (float)x0;
  //   const float dy = image_point.y() - (float)y0;
  //   const float dx1 = 1.f-dx;
  //   const float dy1 = 1.f-dy;
  //   std::cerr << "{" << x0 << "," << y0 << ":" << v00[0] << "}" << std::endl;  
    
  //   value =
  //     (v00 * dx1 + v01 * dx) * dy1 +
  //     (v10 * dx1 + v11 * dx) * dy;
  //   return true;
  // }

  
  void foldFloat5Image(Float5Image& dest,
		       const FloatImage& intensity,
		       const FloatImage& depth,
		       const Float3Image& normals);

  void unfoldFloat5Image(FloatImage& intensity,
			 FloatImage& depth,
			 Float3Image& normals,
			 const Float5Image& src);

  void makeCloud(srrg_core::Cloud3D& cloud,
		 const Float5Image& src,
		 const Float3Image& direction_vectors,
		 const UnsignedCharImage& mask=UnsignedCharImage());

  void assembleFloat5Image(Float3Image& image3_dst,
			   const Float5Image& error_image,
			   const float intensity_offset=0.,
			   const float intensity_scale=1.,
			   const float depth_offset=0.,
			   const float depth_scale=1.,
			   const float normals_offset=0.5,
			   const float normals_scale=0.5);

  void stack3Images(Float3Image& dest,
		    const Float3Image& src1,
		    const Float3Image& src2,
		    const Float3Image& src3);

  // bdc, for evaluation in TUM format only
  typedef Eigen::Matrix<float, 7, 1> Vector7f;
  Vector7f t2vFull(const Eigen::Isometry3f& iso);
  
}
