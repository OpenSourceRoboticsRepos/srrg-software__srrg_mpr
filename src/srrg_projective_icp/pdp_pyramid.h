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

  /**
     one pixel of a pyramid image with point ad derivatives
     point[0]: intensity
     point[1]: depth
     point[2-4]: nx, ny, nz

     derivative has two columns
     derivatives.col(0): col derivative
     derivatives.col(1): row derivative
   */
  struct PDPPyramidImageEntry{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Vector5f   point;
    Matrix5_2f derivatives;
  };

  // this is basically a 2D grid of points
  typedef srrg_core::Vector2D<PDPPyramidImageEntry, Eigen::aligned_allocator<PDPPyramidImageEntry> >
  PDPPyramidImage;

  /**
     IT IS MEANT TO BE A STUPID STORAGE OBJECT

     this contains one level of the images and cloud in the pyramid
     stores
     - the image and the derivatives (in image)
     - the valid mask
     - the camera matrix
     - the size of the images
     - the cloud

     can be initialized from three separate channels
     It only supprts bilinear interpolation
     It is written by the PDPPyramidGenerator. All others should just read from it.

     The data can be exported in cv images using the getChannel function.
   */
  struct PDPPyramidLevel {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    enum CameraType { Pinhole, Spherical };

    //ctor, allocates storage
    PDPPyramidLevel(int rows_=0, int cols_=0);

    PDPPyramidLevel(const PDPPyramidLevel& other) = default;
    PDPPyramidLevel& operator=(const PDPPyramidLevel& other) = default;

    //resize_operator, allocates storage
    void resize(int rows_, int cols_);


    // initializes a pyramid level from a triplet.
    // derivatives, mask and cloud are untouched
    void initialize(const FloatImage& intensity,
		    const FloatImage& depth,
		    const Float3Image& normals);


    enum ChannelType {Depth=0x1, Intensity=0x2, Normals=0x3};
    enum ChannelMode {Plain=0x1, RowDerivative=0x2, ColumnDerivative=0x3};
    // extracts a channel from a pyramid level. It does some computation
    // and it is not intended to be used in production
    cv::Mat getChannel(ChannelType type, ChannelMode mode) const;

    // returns a Float3Image having 9 quadrants with
    // intensity, depth and normals
    // di, dd, dn /drows
    // di, dd, dn /dcols
    
    cv::Mat getTiledChannels() const;
    
    // interpolates if possible the value of point and derivative
    // using bilinear interpolation
    // @param point: the 5d point (overwritten)
    // @param derivative: the 5d derivative by rows and cols (overwritted)
    // @param image_point: the point x:cols, y rows
    // @returns false on failure  (e.g.a point is masked)
    bool getSubPixel(Vector5f& p, Matrix5_2f& d, const Eigen::Vector2f& image_point) const;

    // this one scales the level by only copying the mask and the point components of the pyramid image
    // @param dest is the pyramid level where to write.
    // The scaling factor is inferred by the destination. Rows and cols of dest
    // of dest should be perfect dividers of rows and dest of the current object;
    void scale(PDPPyramidLevel& dest) const;

    UnsignedCharImage mask;        //< invalid pizels are 1
    PDPPyramidImage image;    //< image with all stuff;

    float min_depth;                 //< minimum depth of the cloud
    float max_depth;                 //< max depth of the cloud
    int rows;                      //< num rows of all images the level
    int cols;                      //< num cols of all images
    Eigen::Matrix3f camera_matrix; //< camera matrix for level
    Eigen::Isometry3f sensor_offset = Eigen::Isometry3f::Identity();
    Cloud3D cloud;                 //< cloud of rich points (point, normal, rgb)
    CameraType camera_type;        //< pinhole or speherical
    bool has_intensity;            //< true if intensity is provided
   };


  // vector to store a pyramid of images
  typedef std::vector<PDPPyramidLevel, Eigen::aligned_allocator<PDPPyramidLevel> > PDPPyramidLevelVector;
  typedef PDPPyramidLevelVector PDPPyramid;
}
