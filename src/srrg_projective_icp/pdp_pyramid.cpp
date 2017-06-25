#include "pdp_pyramid.h"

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
  }

  void PDPPyramidLevel::resize(int rows_, int cols_) {
    PDPPyramidLevel::rows=rows_;
    PDPPyramidLevel::cols=cols_;
    if (rows && cols) {
      depth.create(rows, cols);
      gray.create(rows, cols);
      normals.create(rows,cols);
      mask.create(rows, cols);
      full.create(rows,cols);
      full_derivative_r.create(rows, cols);
      full_derivative_c.create(rows, cols);
      pyramid_image.resize(rows,cols);
    }
  }

  void PDPPyramidLevel::updatePyramidFromImages() {
    for (int r=0; r<rows; ++r){
      const Vec5f* p_ptr = full.ptr<const Vec5f>(r);
      const Vec5f* dr_ptr = full_derivative_r.ptr<const Vec5f>(r);
      const Vec5f* dc_ptr = full_derivative_c.ptr<const Vec5f>(r);
      PyramidImageEntry* dest_ptr=pyramid_image.rowPtr(r);
      for (int c=0; c<cols; ++c, ++p_ptr, ++dr_ptr, ++dc_ptr, ++dest_ptr){
	const Vec5f& p=*p_ptr;
	const Vec5f& dr=*dr_ptr;
	const Vec5f& dc=*dc_ptr;
	PyramidImageEntry& dest=*dest_ptr;
	dest.point << p[0], p[1], p[2], p[3], p[4];
	dest.derivatives <<
	  dc[0], dr[0],
	  dc[1], dr[1],
	  dc[2], dr[2],
	  dc[3], dr[3],
	  dc[4], dr[4];
      }
    }
  }

  void PDPPyramidLevel::updateImagesFromPyramid() {
    for (int r=0; r<rows; ++r){
      Vec5f* p_ptr = full.ptr<Vec5f>(r);
      Vec5f* dr_ptr = full_derivative_r.ptr<Vec5f>(r);
      Vec5f* dc_ptr = full_derivative_c.ptr<Vec5f>(r);
      const PyramidImageEntry* src_ptr=pyramid_image.rowPtr(r);
      for (int c=0; c<cols; ++c, ++p_ptr, ++ dr_ptr, ++dc_ptr, ++src_ptr){
	Vec5f& p=*p_ptr;
	Vec5f& dr=*dr_ptr;
	Vec5f& dc=*dc_ptr;
	const PyramidImageEntry& src=*src_ptr;
	p[0]=src.point(0);
	p[1]=src.point(1);
	p[2]=src.point(2);
	p[3]=src.point(3);
	p[4]=src.point(4);

	dc[0]=src.derivatives(0,0);
	dc[1]=src.derivatives(1,0);
	dc[2]=src.derivatives(2,0);
	dc[3]=src.derivatives(3,0);
	dc[4]=src.derivatives(4,0);

	dr[0]=src.derivatives(0,1);
	dr[1]=src.derivatives(1,1);
	dr[2]=src.derivatives(2,1);
	dr[3]=src.derivatives(3,1);
	dr[4]=src.derivatives(4,1);
      }
      
    }
  }

}
