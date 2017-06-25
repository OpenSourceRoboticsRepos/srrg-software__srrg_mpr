#pragma once
#include <iostream>
#include <srrg_system_utils/system_utils.h>
#include <srrg_types/cloud_3d.h>
#include <srrg_types/vector_2d.h>
#include <vector>

namespace srrg_projective_icp {
  using srrg_core::Float3Image;
  using srrg_core::RawDepthImage;
  using srrg_core::Float5Image;
  using srrg_core::FloatImage;
  using srrg_core::IntImage;
  using srrg_core::UnsignedCharImage;
  using srrg_core::Cloud3D;
  typedef Eigen::Matrix<float, 5, 1> Vector5f;
  typedef Eigen::Matrix<float, 5, 2> Matrix5_2f;

  struct PyramidImageEntry{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Vector5f   point;
    Matrix5_2f derivatives;
  };
  typedef srrg_core::Vector2D<PyramidImageEntry, Eigen::aligned_allocator<PyramidImageEntry> >
  PyramidImage;

  /**
     this contains one level of the images and cloud in the pyramid
   */
  struct PDPPyramidLevel {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    //ctor, allocates storage
    PDPPyramidLevel(int rows_=0, int cols_=0);

    //resize_operator, allocates storage
    void resize(int rows_, int cols_);
    
    int rows;                      //< num rows of all images the level
    int cols;                      //< num cols of all images
    Eigen::Matrix3f camera_matrix; //< camera matrix for level
    FloatImage depth;              //< depth image (mm) 
    FloatImage gray;               //< gray image, white is 1.0f 
    Float3Image normals;           //<3 channels of normals
    UnsignedCharImage mask;        //< mask of invalid pixels, 1 means pixel is bad
    Float5Image full;              //< 5 channels image [intensity, depth, nx, ny, nz]
    Float5Image full_derivative_r; //< derivative on rows of full
    Float5Image full_derivative_c; //< derivative on cols of full
    Cloud3D cloud;                 //< cloud of rich points (point, normal, rgb)

    void updatePyramidFromImages();
    void updateImagesFromPyramid();
    inline bool getSubPixel(Vector5f& p, Matrix5_2f& d, const Eigen::Vector2f& image_point) const;
    
    PyramidImage pyramid_image;    //< image with all stuff;
  };

  bool PDPPyramidLevel::getSubPixel(Vector5f& point,
				    Matrix5_2f& derivative,
				    const Eigen::Vector2f& image_point) const {
    int x0 = image_point.x();
    int y0 = image_point.y();
    if (! pyramid_image.inside(y0,x0)) return false;

    int x1 = x0 + 1;
    int y1 = y0 + 1;
    if (! pyramid_image.inside(y1,x1)) return false;
    if (mask.at<unsigned char>(y0,x0)
	|| mask.at<unsigned char>(y0,x1)
	|| mask.at<unsigned char>(y1,x0)
	|| mask.at<unsigned char>(y1,x1))
      return false;

    const PyramidImageEntry& p00 = pyramid_image(y0,x0);
    const PyramidImageEntry& p01 = pyramid_image(y0,x1);
    const PyramidImageEntry& p10 = pyramid_image(y1,x0);
    const PyramidImageEntry& p11 = pyramid_image(y1,x1);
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

  // vector to store a pyramid of images
  typedef std::vector<PDPPyramidLevel, Eigen::aligned_allocator<PDPPyramidLevel> > PDPPyramidLevelVector;
  typedef PDPPyramidLevelVector PDPPyramid;
}
