#include "pdp_utils.h"

namespace srrg_projective_icp {
  using namespace srrg_core;

  void foldFloat5Image(Float5Image& dest,
		       const FloatImage& intensity,
		       const FloatImage& depth,
		       const Float3Image& normals) {
    assert(intensity.size()==depth.size()&&
	   intensity.size()==normals.size());
    int rows=intensity.rows;
    int cols=intensity.cols;
    dest.create(rows,cols);
    for (int r=0; r<rows; ++r){
      const float* intensity_ptr=intensity.ptr<const float>(r);
      const float* depth_ptr=depth.ptr<const float>(r);
      const cv::Vec3f* normals_ptr=normals.ptr<const cv::Vec3f>(r);
      srrg_core::Vec5f* dest_ptr=dest.ptr<srrg_core::Vec5f>(r);
      for (int c=0; c<cols; ++c, ++intensity_ptr, ++depth_ptr, ++normals_ptr, ++dest_ptr) {
	srrg_core::Vec5f& point=*dest_ptr;
	const cv::Vec3f& n=*normals_ptr;
	point[0]=*intensity_ptr;
	point[1]=*depth_ptr;
	point[2]=n[0];
	point[3]=n[1];
	point[4]=n[2];
      }
    }
  }
  

  void unfoldFloat5Image(FloatImage& intensity,
			 FloatImage& depth,
			 Float3Image& normals,
			 const Float5Image& src) {
    int rows=src.rows;
    int cols=src.cols;
    intensity.create(rows,cols);
    depth.create(rows,cols);
    normals.create(rows,cols);
    
    for (int r=0; r<rows; ++r){
      float* intensity_ptr=intensity.ptr<float>(r);
      float* depth_ptr=depth.ptr<float>(r);
      cv::Vec3f* normals_ptr=normals.ptr<cv::Vec3f>(r);
      const srrg_core::Vec5f* src_ptr=src.ptr<const srrg_core::Vec5f>(r);
      for (int c=0; c<cols; ++c, ++intensity_ptr, ++depth_ptr, ++normals_ptr, ++src_ptr) {
	const srrg_core::Vec5f& point=*src_ptr;
	cv::Vec3f& n=*normals_ptr;
	*intensity_ptr=point[0];
	*depth_ptr=point[1];
	n[0]=point[2];
	n[1]=point[3];
	n[2]=point[4];
      }
    }
  }

  void makeCloud(srrg_core::Cloud3D& cloud,
		 const Float5Image& src,
		 const Float3Image& direction_vectors,
		 const UnsignedCharImage& mask){
    int rows=src.rows;
    int cols=src.cols;
    cloud.resize(rows*cols);
    int num_points=0;
    for (int r=0; r<rows; ++r){
      const unsigned char* mask_ptr= mask.empty() ? 0 : mask.ptr<const unsigned char>(r);
      const srrg_core::Vec5f* src_ptr=src.ptr<const srrg_core::Vec5f>(r);
      const cv::Vec3f* dir_ptr=direction_vectors.ptr<const cv::Vec3f>(r);
      for (int c=0; c<cols; ++c, ++src_ptr, ++dir_ptr) {
	const srrg_core::Vec5f& p=*src_ptr;
	if (!mask_ptr || !*mask_ptr){
	  srrg_core::RichPoint3D& cloud_point = cloud[num_points];
	  Eigen::Map<const Eigen::Vector3f> dir(&((*dir_ptr)[0]));
	  Eigen::Map<const Eigen::Vector3f> normal(&p[2]);
	  const float& intensity=p[0];
	  const float& depth=p[1];
	  cloud_point=srrg_core::RichPoint3D(dir*depth,
					     normal,
					     1.,
					     Eigen::Vector3f(intensity, intensity, intensity));
	  ++num_points;
	}
	
	if (mask_ptr){
	  ++mask_ptr;
	}
      }
    }
    if (num_points)
      cloud.resize(num_points);
    else
      cloud.clear();
  }


    void assembleFloat5Image(Float3Image& image3_dst,
			   const Float5Image& error_image,
			   const float intensity_offset,
			   const float intensity_scale,
			   const float depth_offset,
			   const float depth_scale,
			   const float normals_offset,
			   const float normals_scale) {
    int rows=error_image.rows;
    int cols=error_image.cols;
    image3_dst.create(rows, cols*3);
    
    cv::Mat dest_intensity=image3_dst(cv::Rect(0,0,cols,rows));
    cv::Mat dest_depth=image3_dst(cv::Rect(cols, 0, cols, rows));
    cv::Mat dest_normals=image3_dst(cv::Rect(2*cols, 0, cols, rows));
    srrg_core::FloatImage intensity;
    srrg_core::FloatImage depth;
    srrg_core::Float3Image normals;
    
    unfoldFloat5Image(intensity,depth,normals,error_image);
    intensity*=intensity_scale;
    intensity+=intensity_offset;
    cvtColor(intensity,dest_intensity,CV_GRAY2BGR);
    
    depth*=depth_scale;
    depth+=depth_offset;
    cvtColor(depth,dest_depth,CV_GRAY2BGR);

    normals*=normals_scale;
    normals+=cv::Vec3f(normals_offset,
		       normals_offset,
		       normals_offset);
    normals.copyTo(dest_normals);
    
  }

  void stack3Images(Float3Image& dest,
		    const Float3Image& src1,
		    const Float3Image& src2,
		    const Float3Image& src3){
    int cols=src1.cols;
    assert(src1.cols==src2.cols && src1.cols==src3.cols);
    int total_rows=src1.rows+src2.rows+src3.rows;
    dest.create(total_rows, cols);
    
    Float3Image dest1=dest(cv::Rect(0,        0,                   cols, src1.rows));
    Float3Image dest2=dest(cv::Rect(0,        src1.rows,           cols, src2.rows));
    Float3Image dest3=dest(cv::Rect(0,        src1.rows+src2.rows, cols, src3.rows));
    src1.copyTo(dest1);
    src2.copyTo(dest2);
    src3.copyTo(dest3);
  }

}
