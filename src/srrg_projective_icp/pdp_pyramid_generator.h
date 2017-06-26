#pragma once
#include <iostream>
#include <srrg_types/cloud_3d.h>
#include <vector>
#include "pdp_pyramid.h"

namespace srrg_projective_icp {

  /** Parameters for one level */
  struct PDPLevelParameters {
    PDPLevelParameters(int s = 1, int it = 10) {
      scale = s;
      iterations = it;
    }
    int scale;
    int iterations;
  };

  
  /** Parameters for all levels
      lower resolution (higher scaling) goes first
   */
  typedef std::vector<PDPLevelParameters> PDPLevelParametersVector;



  /**
     Pyramid Generator class. Follows the init, set, compute paradigm.
     
     On creation: 
     initialize it by setting: 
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

    //! policy to filter the derivatives
    enum FilterPolicy { Ignore, Suppress, Clamp };

    PDPPyramidGenerator(const Eigen::Matrix3f& K=Eigen::Matrix3f::Identity());

    // d_tors
    ~PDPPyramidGenerator() {}

    //! sets camera matrix
    inline void setCameraMatrix(const Eigen::Matrix3f& camera_matrix) {
      if (_camera_matrix==camera_matrix)
	return;
      _camera_matrix=camera_matrix;
      _containers_ready=false;
    }

    //! set rows and cols of an image
    inline void setRowsCols(const int rows, const int cols) {
      _rows = rows;
      _cols = cols;
      _containers_ready=false;
    }

    //! sets the images. Remember to call compute() affterwards
    void setImages(const srrg_core::RawDepthImage& raw_depth,
		   const srrg_core::RGBImage& raw_rgb);
    
    
    //! input image camera matrix accessor
    inline Eigen::Matrix3f cameraMatrix() { return _camera_matrix; }

    //! parameters for the levels
    inline PDPLevelParametersVector levelParameters() {
      return _level_parameters;
    }

    //! retrieves the pyramid vector calculated after compute
    inline PDPPyramid& pyramidLevels() {return _pyramid_levels;}
    
    // adds a level at the end of the parameter vector
    void addLevelParameter(const int scale, const int iterations);
    
    inline void setPDPLevelParameters(const PDPLevelParametersVector& l_p_v) {
      _level_parameters = l_p_v;
      _containers_ready=false;
    }
 
 
    //! window for computing cross product in normal calculation
    inline void setNormalCrossRegionSize(int region) {_normal_cross_region_size=region;}
    inline int normalCrossRegionSize() const {return _normal_cross_region_size;}

    //! max distance between points used in criss product for normals
    inline void setNormalMaxEndpointDistance(float med) { _normal_max_endpoint_distance=med; }
    inline float normalMaxEndpointDistance() const { _normal_max_endpoint_distance; }

    //! window for blurring the normals after criss product
    inline int normalBlurRegionSize() const {return _normal_blur_region_size;}
    inline void setNormalBlurRegionSize(int region) {_normal_blur_region_size=region;}

    //! sets the short and far range for the depth image
    inline void setMinMaxDepth(float min_depth, float max_depth) {
      _min_depth=min_depth;
      _max_depth=max_depth;
    }

    //! image derivatives above these values are threated depending on policy 
    inline void setDerivativeFilteringThresholds(float intensity, float depth, float normals) {
      _intensity_derivative_threshold=intensity;
      _depth_derivative_threshold=depth;
      _normals_derivative_threshold=normals;
    }

    //! image derivatives above the threshold bectors are treated according to policy
    //! Ignore: the values are unchanged
    //! Clamp: the values are saturated to the threshold
    //! Suppress: the point is ignored by adding a 1 to the mask
    inline void setDerivativeFilteringPolicies(FilterPolicy intensity,
					       FilterPolicy depth,
					       FilterPolicy normals){
      _intensity_policy=intensity;
      _depth_policy=depth;
      _normals_policy=normals;
    }

    //! calculates the pyramid (stored in _pyramid_levels)
    //! based on the configuration set
    void compute();
    
  private:

    
    //! prepares the storage
    void prepareContainers();

  
    inline  bool valid() const {
      return _rows > 0 && _cols > 0 && _containers_ready;
    }

    // asserts if the images are compatible with config
    void checkImageSizes(const srrg_core::RawDepthImage& depth_image,
			  const srrg_core::RGBImage& rgb_image);

    // computes the derivatives and applies the filtering
    void computeDerivatives(PDPPyramidLevel& level);

    void makeCloud(PDPPyramidLevel& level,
		   const Float3Image& direction_vectors);
    
    PDPPyramid _pyramid_levels;                      //< configuration
    
    bool _containers_ready;                                  //< true if the storage has been prepared


    
    
    //! where the parameters are stored
    PDPLevelParametersVector _level_parameters;
    
    float _min_depth;                                        //< min depth (below is masked)
    float _max_depth;                                        //< max depth (above is masked)

    //! pixel window for cross product calc of normals
    int _normal_cross_region_size; 

    //! pixel window for blurring normals
    int _normal_blur_region_size;                             

    //! max metric distance between points in normal calculation
    float _normal_max_endpoint_distance;                      


    /*parameters computed from the current image pair*/

    Eigen::Matrix3f _camera_matrix;                          //< camera_matrix
    int _rows;                                               //< rows of the input image
    int _cols;                                               //< cols of input image
    srrg_core::RawDepthImage _raw_depth;                     //< depth image (uint16)
    srrg_core::UnsignedCharImage _raw_intensity;             //< intensity (0-255) (uint8)
    srrg_core::FloatImage _depth;                            //< depth image (mm)
    srrg_core::FloatImage _intensity;                        //< grayscale image
    srrg_core::UnsignedCharImage _mask;                      //< invalid pixels in source
    Float3Image _normals;                                    //< normals of input image
    Float3Image _points;                                     //< 2D points of input image
    


    
    /* derivatives filtering */
    
    //! if der intensity is above this value, something happens
    //! depending on the policy
    float _intensity_derivative_threshold;

    //! the policy
    //! - Ignore: nothing happens,
    //! - Suppress: point discarded
    //! - Clamp: the derivative is saturated to threshold (default ignore)
    FilterPolicy _intensity_policy;            

    //! depth filtering threshold
    float _depth_derivative_threshold;
    //! policy: default for this is Suppress
    FilterPolicy _depth_policy;
    

    //! normal filtering threshold
    float _normals_derivative_threshold;
    //! policy: default is clamp
    FilterPolicy _normals_policy;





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
