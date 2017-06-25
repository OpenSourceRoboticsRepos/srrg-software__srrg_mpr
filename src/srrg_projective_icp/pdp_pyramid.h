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

    void updatePyramidImage();
    PyramidImage pyramid_image;    //< image with all stuff;
  };

  // vector to store a pyramid of images
  typedef std::vector<PDPPyramidLevel, Eigen::aligned_allocator<PDPPyramidLevel> > PDPPyramidLevelVector;
  typedef PDPPyramidLevelVector PDPPyramid;
}
