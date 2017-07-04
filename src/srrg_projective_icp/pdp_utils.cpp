#include "pdp_utils.h"

namespace srrg_projective_icp {
  using namespace srrg_core;

  Float3Image replicateChannels(const FloatImage& src) {
    int rows=src.rows;
    int cols=src.cols;
    Float3Image dest;
    dest.create(rows, cols);
    for (int r=0; r<rows; ++r){
      cv::Vec3f* dest_ptr=dest.ptr<cv::Vec3f>(r);
      const float* src_ptr=src.ptr<const float>(r);
      for(int c=0; c<cols; ++c, ++dest_ptr, ++src_ptr){
	cv::Vec3f& v=*dest_ptr;
	v[0]=v[1]=v[2]=*src_ptr;
      }
    }
    return dest;
  }

  void tileImages(cv::Mat& dest, const std::vector<cv::Mat> src_images, bool horizontal) {
    if (horizontal) {
      int dest_cols=0;
      int dest_rows=0;
      int dest_type=-1;
      for (const cv::Mat& src: src_images) {
    	if (dest_rows>0 && src.rows!=dest_rows)
	  throw std::runtime_error("error in horizontal tile, rows should match");
    	if (dest_type>=0 && src.type()!=dest_type)
	  throw std::runtime_error("error in horizontal tile, rows should match");
	dest_rows=src.rows;
	dest_cols+=src.cols;
	dest_type=src.type();
      }
      dest.create(dest_rows, dest_cols, dest_type);

      int current_col=0;
      for (const cv::Mat& src: src_images) {
	cv::Mat dest_rect=dest(cv::Rect(current_col, 0, src.cols, src.rows));
	src.copyTo(dest_rect);
	current_col+=src.cols;
      }
    } else {
      int dest_cols=0;
      int dest_rows=0;
      int dest_type=-1;
      for (const cv::Mat& src: src_images) {
    	if (dest_cols>0 && src.cols!=dest_cols)
	  throw std::runtime_error("error in horizontal tile, rows should match");
    	if (dest_type>=0 && src.type()!=dest_type)
	  throw std::runtime_error("error in horizontal tile, rows should match");
	dest_rows+=src.rows;
	dest_cols=src.cols;
	dest_type=src.type();
      }
      dest.create(dest_rows, dest_cols, dest_type);

      int current_row=0;
      for (const cv::Mat& src: src_images) {
	cv::Mat dest_rect=dest(cv::Rect(0, current_row, src.cols, src.rows));
	src.copyTo(dest_rect);
	current_row+=src.rows;
      }
    }
  }

  // bdc, for evaluation in TUM format only
  Vector7f t2vFull(const Eigen::Isometry3f& iso){
    Vector7f v;
    v.head<3>() = iso.translation();
    Eigen::Quaternionf q(iso.linear());
    v(3) = q.x();
    v(4) = q.y();
    v(5) = q.z();
    v(6) = q.w();
    return v;
  }

}
