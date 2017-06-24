#include "cv_display_utils.h"
#include "srrg_projective_icp/pyramid_calculator.h"

namespace srrg_projective_icp {
  using namespace std;
  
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
