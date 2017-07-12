#include "pdp_pyramid.h"
#include "pdp_utils.h"

namespace srrg_projective_icp {
  using srrg_core::Float3Image;
  using srrg_core::RawDepthImage;
  using srrg_core::Float5Image;
  using srrg_core::FloatImage;
  using srrg_core::IntImage;
  using srrg_core::UnsignedCharImage;
  using srrg_core::Cloud3D;
  using srrg_core::Vec5f;

  PDPPyramidLevel::PDPPyramidLevel(int rows_, int cols_) {
    resize(rows_,cols_);
    min_depth=0;
    max_depth=0;
    has_intensity = true;
  }

  void PDPPyramidLevel::resize(int rows_, int cols_) {
    PDPPyramidLevel::rows=rows_;
    PDPPyramidLevel::cols=cols_;
    if (rows && cols) {
      mask.create(rows, cols);
      image.resize(rows,cols);
    }
  }

  void PDPPyramidLevel::initialize(const FloatImage& intensity,
				   const FloatImage& depth,
				   const Float3Image& normals) {
    cv::Size s(cols, rows);
    if(has_intensity && intensity.size()!=s)
      throw std::runtime_error("image size mismatch");
    if (depth.size()!=s || normals.size()!=s ){
      throw std::runtime_error("image size mismatch");
    }
    for (int r=0; r<rows; ++r){
      const float* i_ptr = intensity.ptr<const float>(r); //bdc, may explode
      const float* d_ptr = depth.ptr<const float>(r);
      const cv::Vec3f* n_ptr = normals.ptr<const cv::Vec3f>(r);
      PDPPyramidImageEntry* dest_ptr=image.rowPtr(r);
      for (int c=0; c<cols; ++c, ++d_ptr, ++n_ptr, ++dest_ptr){
	const cv::Vec3f& n=*n_ptr;
	PDPPyramidImageEntry& dest=*dest_ptr;
    if(has_intensity) {
      dest.point << *i_ptr , *d_ptr, n[0], n[1], n[2];
      ++i_ptr;
    }else
      dest.point << 0.f , *d_ptr, n[0], n[1], n[2];

      }
    }
  }

  bool PDPPyramidLevel::getSubPixel(Vector5f& point,
				    Matrix5_2f& derivative,
				    const Eigen::Vector2f& image_point) const {
    int x0 = image_point.x();
    int y0 = image_point.y();
    if (! image.inside(y0,x0)) return false;

    int x1 = x0 + 1;
    int y1 = y0 + 1;
    if (! image.inside(y1,x1)) return false;
    if (mask.at<unsigned char>(y0,x0)
	|| mask.at<unsigned char>(y0,x1)
	|| mask.at<unsigned char>(y1,x0)
	|| mask.at<unsigned char>(y1,x1))
      return false;

    const PDPPyramidImageEntry& p00 = image(y0,x0);
    const PDPPyramidImageEntry& p01 = image(y0,x1);
    const PDPPyramidImageEntry& p10 = image(y1,x0);
    const PDPPyramidImageEntry& p11 = image(y1,x1);
    const float dx = image_point.x() - (float)x0;
    const float dy = image_point.y() - (float)y0;
    const float dx1 = 1.f-dx;
    const float dy1 = 1.f-dy;

    point =
      (p00.point * dx1 + p01.point * dx) * dy1 +
      (p10.point * dx1 + p11.point * dx) * dy;

    derivative =
      (p00.derivatives * dx1 + p01.derivatives * dx) * dy1 +
      (p10.derivatives * dx1 + p11.derivatives * dx) * dy;
    return true;
  }
  
  cv::Mat PDPPyramidLevel::getChannel(PDPPyramidLevel::ChannelType type,
				      PDPPyramidLevel::ChannelMode mode) const {
    cv::Mat dest;
    int cv_type=0;
    int offset=0;
    int count=1;
    
    switch (type){
    case Intensity:
      cv_type=CV_32FC1;
      offset=0;
      count=1;
      break;
    case Depth:
      cv_type=CV_32FC1;
      offset=1;
      count=1;
      break;
     case Normals:
      cv_type=CV_32FC3;
      count=3;
      offset=2;
      break;
    }
    dest.create(rows, cols, cv_type);
    for (int r=0; r<rows; ++r){
      const PDPPyramidImageEntry* entry_ptr=image.rowPtr(r);
      float* dest_ptr=dest.ptr<float>(r);
      for (int c=0; c<cols; ++c, ++entry_ptr){
	const PDPPyramidImageEntry& entry = *entry_ptr;
	Vector5f src;
	switch (mode) {
	case Plain:
	  src=entry.point; break;
	case RowDerivative:
	  src=entry.derivatives.col(1); break;
	case ColumnDerivative:
	  src=entry.derivatives.col(0); break;
	}
	for(int k=0; k<count; ++k, ++dest_ptr)
	  *dest_ptr=src[offset+k];
      }
    }
    return dest;
  }

  void PDPPyramidLevel::scale(PDPPyramidLevel& dest) const {
    if (rows % dest.rows) {
      throw std::runtime_error("PDPPyramidLevel::scale: the rows of dest should divide perfectly the rows of this");
    }
    if (cols % dest.cols) {
      throw std::runtime_error("PDPPyramidLevel::scale: the rows of dest should divide perfectly the rows of this");
    }
    
    int row_skip=rows/dest.rows;
    int col_skip=cols/dest.cols;
    int src_r=0;
    for (int r=0; r<dest.rows; ++r, src_r+=row_skip){
      const PDPPyramidImageEntry* src_ptr=image.rowPtr(src_r);
      PDPPyramidImageEntry* dest_ptr=dest.image.rowPtr(r);

      const unsigned char* src_mask_ptr=mask.ptr<const unsigned char>(src_r);
      unsigned char* dest_mask_ptr=dest.mask.ptr<unsigned char>(r);
      
      for (int c=0; c<dest.cols; ++c,
	     ++dest_ptr,
	     ++dest_mask_ptr,
	     src_ptr+=col_skip,
	     src_mask_ptr+=col_skip
	   ){
	dest_ptr->point = src_ptr->point;
	*dest_mask_ptr = *src_mask_ptr;
      }
    }
  }

  cv::Mat PDPPyramidLevel::getTiledChannels() const {
    std::vector<cv::Mat> pyr_tiles(3); // these are the row stripes of the final image

    // no offset no scaling on intensity
    // no offset, scaling at 0.3 on depth
    // default for normals

    // original
    std::vector<cv::Mat> stripe(3);
    stripe[0]=replicateChannels(getChannel(PDPPyramidLevel::Intensity, PDPPyramidLevel::Plain));

    stripe[1]=
      replicateChannels(getChannel(PDPPyramidLevel::Depth, PDPPyramidLevel::Plain));
    stripe[1]*=(1./max_depth);
      
    stripe[2] = getChannel(PDPPyramidLevel::Normals, PDPPyramidLevel::Plain);
    stripe[2]*=0.5;
    stripe[2]+=cv::Vec3f(0.5,0.5, 0.5);
    tileImages(pyr_tiles[0], stripe,true);

    // rows
    stripe[0]=replicateChannels(getChannel(PDPPyramidLevel::Intensity, PDPPyramidLevel::RowDerivative));

    stripe[1]=
      replicateChannels(getChannel(PDPPyramidLevel::Depth, PDPPyramidLevel::RowDerivative));
    stripe[1]*=0.3;
      
    stripe[2] = getChannel(PDPPyramidLevel::Normals, PDPPyramidLevel::RowDerivative);
    stripe[2]*=0.5;
    stripe[2]+=cv::Vec3f(0.5,0.5, 0.5);
    tileImages(pyr_tiles[1], stripe,true);

    // cols
    stripe[0]=replicateChannels(getChannel(PDPPyramidLevel::Intensity, PDPPyramidLevel::ColumnDerivative));

    stripe[1]=
      replicateChannels(getChannel(PDPPyramidLevel::Depth, PDPPyramidLevel::ColumnDerivative));
    stripe[1]*=0.3;
      
    stripe[2] = getChannel(PDPPyramidLevel::Normals, PDPPyramidLevel::ColumnDerivative);
    stripe[2]*=0.5;
    stripe[2]+=cv::Vec3f(0.5,0.5, 0.5);
    tileImages(pyr_tiles[2], stripe,true);
    cv::Mat total_pyramid_image;
      
    tileImages(total_pyramid_image, pyr_tiles, false);
    return total_pyramid_image;
  }
  
}
