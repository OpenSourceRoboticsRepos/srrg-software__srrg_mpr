#pragma once
#include <iostream>
#include <srrg_system_utils/system_utils.h>
#include <srrg_types/cloud_3d.h>
#include <vector>

namespace srrg_projective_icp {
  using srrg_core::Float3Image;
  using srrg_core::RawDepthImage;
  using srrg_core::Float5Image;
  using srrg_core::FloatImage;
  using srrg_core::IntImage;
  using srrg_core::UnsignedCharImage;
  using srrg_core::Cloud3D;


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
     this contains one level of the images and cloud in the pyramid
   */
  struct PDPPyramidLevel {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    PDPPyramidLevel(int rows_=0, int cols_=0) {
      rows=rows_;
      cols=cols_;
      if (rows && cols) {
	depth.create(rows, cols);
	gray.create(rows, cols);
	normals.create(rows,cols);
	mask.create(rows, cols);
	full.create(rows,cols);
	full_derivative_r.create(rows, cols);
	full_derivative_c.create(rows, cols);
      }
    }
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
  };

  // vector to store a pyramid of images
  typedef std::vector<PDPPyramidLevel, Eigen::aligned_allocator<PDPPyramidLevel> > PDPPyramidLevelVector;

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

     The result is stored in a PDPPyramidLevelVector kept internally.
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

    //! enable/disable debug information
    inline void setDebug(const bool debug) { _debug = debug; }

    //! sets camera matrix
    inline void setCameraMatrix(const Eigen::Matrix3f& camera_matrix) {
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
    void setImages(const srrg_core::RawDepthImage& depth_image,
		   const srrg_core::RGBImage& rgb_image);
    
    
    //! input image camera matrix accessor
    inline Eigen::Matrix3f cameraMatrix() { return _camera_matrix; }

    //! parameters for the levels
    inline PDPLevelParametersVector levelParameters() {
      return _level_parameter_vector;
    }

    //! retrieves the pyramid vector calculated after compute
    inline PDPPyramidLevelVector& pyramidLevels() {return _pyramid_levels;}
    
    // adds a level at the end of the parameter vector
    void addLevelParameter(const int scale, const int iterations);
    
    inline void setPDPLevelParameters(const PDPLevelParametersVector& l_p_v) {
      _level_parameter_vector = l_p_v;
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
    
    PDPPyramidLevelVector _pyramid_levels;                      //< configuration
    Eigen::Matrix3f _camera_matrix;                          //< camera_matrix
    int _rows;                                               //< rows of the input image
    int _cols;                                               //< cols of input image
    srrg_core::RawDepthImage _raw_depth_image;               //< depth image (uint16)
    srrg_core::FloatImage _depth_image;                      //< depth image (mm)
    srrg_core::FloatImage _gray_image;                       //< grayscale image
    srrg_core::UnsignedCharImage _mask_image;                //< high level mask

    bool _containers_ready;                                  //< true if the storage has been prepared


    //! image of the direction vectors
    //! of pixels, to compute cloud from image
    Float3Image _direction_vectors_image;

    //! pyramid of direction vectors for fast cloud computation
    std::vector<Float3Image> _direction_vectors_pyramid;

    //! where the parameters are stored
    PDPLevelParametersVector _level_parameter_vector;
    bool _debug = false;

    
    float _min_depth;                                        //< min depth (below is masked)
    float _max_depth;                                        //< max depth (above is masked)

    //! pixel window for cross product calc of normals
    int _normal_cross_region_size; 

    //! pixel window for blurring normals
    int _normal_blur_region_size;                             

    //! max metric distance between points in normal calculation
    float _normal_max_endpoint_distance;                      

  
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
  };
}
