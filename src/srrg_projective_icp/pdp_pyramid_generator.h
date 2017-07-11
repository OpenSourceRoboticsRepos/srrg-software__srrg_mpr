#pragma once
#include <iostream>
#include <srrg_types/cloud_3d.h>
#include <vector>
#include "pdp_pyramid.h"

namespace srrg_projective_icp {

  /**
     Pyramid Generator class. Follows the init, set, compute paradigm.
     
     On creation: 
     initialize it by setting the config object
     - camera matrix, 
     - source image dimensions, 
     - pyramid levels, 
     - distances (min/max depth) and other parameters used to compute the normals
     and filter the derivatives
     
     On usage:
     When a new pair rgb, depth becomes available, 
     - set it with setImages(...)
     - call compute(). This will do the job

     The result is stored in a PDPPyramid kept internally.
     You can copy the result if you need
  */
  
  class PDPPyramidGenerator {

  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    
    struct Config{
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
      enum FilterPolicy { Ignore, Suppress, Clamp };
      int rows                                = 0;
      int cols                                = 0;
      Eigen::Matrix3f camera_matrix           = Eigen::Matrix3f::Identity();
      Eigen::Vector4f spherical_camera_matrix = Eigen::Vector4f::Zero();
      Eigen::Isometry3f sensor_offset         = Eigen::Isometry3f::Identity();
      float min_depth                         = 0.3;
      float max_depth                         = 10.;\
      int normals_cross_region_range          = 3;
      float normals_max_endpoint_distance     = 0.3;
      int normals_blur_region_size            = 3;
      float intensity_derivative_threshold    = 10;
      float depth_derivative_threshold        = 0.5;
      float normals_derivative_threshold      = 0.1;
      FilterPolicy intensity_policy           = Ignore;
      FilterPolicy depth_policy               = Suppress;
      FilterPolicy normals_policy             = Clamp;
      PDPPyramidLevel::CameraType camera_type = PDPPyramidLevel::Pinhole;
      bool has_intensity                      = true;
      std::vector<int> scales;
    };  

    //! policy to filter the derivatives
    enum FilterPolicy { Ignore, Suppress, Clamp };

    PDPPyramidGenerator();

    // d_tors
    ~PDPPyramidGenerator() {}

    //! sets the images. Remember to call compute() affterwards
    void setImages(const srrg_core::RawDepthImage& raw_depth,
		   const srrg_core::RGBImage& raw_rgb);

    //! sets the has_intensity value. Remember to call compute() affterwards
    void setHasIntensity(bool has_intensity){ _config.has_intensity = has_intensity;}

    //! retrieves the pyramid vector calculated after compute
    inline PDPPyramid& pyramid() {return _pyramid;}

    //! calculates the pyramid (stored in _pyramid)
    //! based on the configuration set
    void compute();


    inline const Config& constConfig() const {return _config;}

    inline Config& mutableConfig()  {_containers_ready=false; return _config; }

  private:
    bool _containers_ready;
    Config _config;
    
    PDPPyramid _pyramid;
    
    //! prepares the storage
    void prepareContainers();

  
    // asserts if the images are compatible with config
    void checkImageSizes(const srrg_core::RawDepthImage& depth_image,
			  const srrg_core::RGBImage& rgb_image);

    // computes the derivatives and applies the filtering
    void computeDerivatives(PDPPyramidLevel& level);

    void makeCloud(PDPPyramidLevel& level,
		   const Float3Image& direction_vectors);


    /*high res images and cached quantities*/

    srrg_core::RawDepthImage _raw_depth;                     //< depth image (uint16)
    srrg_core::UnsignedCharImage _raw_intensity;             //< intensity (0-255) (uint8)
    srrg_core::FloatImage _depth;                            //< depth image (mm)
    srrg_core::FloatImage _intensity;                        //< grayscale image
    srrg_core::UnsignedCharImage _mask;                      //< invalid pixels in source
    Float3Image _normals;                                    //< normals of input image
    Float3Image _points;                                     //< 2D points of input image





    /* cached quantities */
    //! image of the direction vectors
    //! of pixels, to compute cloud from image

    Float3Image _direction_vectors;
    // normals after cross product
    Float3Image _cross_normals;

    PDPPyramidLevel _top_pyramid;
    
    // this contains some per level temporaries
    // rewritten during the iterations to avoid newing stuff
    // it will be blasted when we implement the resize operation
    // for pyramid_levels
    struct WorkspaceEntry {
      void resize(int rows, int cols);
      int rows=0;
      int cols=0;
      Float3Image direction_vectors;
      FloatImage  intensity;
      FloatImage  depth;
      Float3Image scaled_normals;
      Float3Image normals;
    };
    std::vector<WorkspaceEntry> _workspace;

  };
}
