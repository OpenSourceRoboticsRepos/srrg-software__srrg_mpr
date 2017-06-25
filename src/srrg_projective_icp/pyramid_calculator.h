#pragma once
#include <iostream>
#include <srrg_system_utils/system_utils.h>
#include <srrg_types/cloud_3d.h>
#include <vector>

namespace srrg_projective_icp {

  struct LevelParameters {
    LevelParameters(int s = 1, int it = 10) {
      scale = s;
      iterations = it;
    }
    int scale;
    int iterations;
  };

  using srrg_core::Float3Image;
  using srrg_core::RawDepthImage;
  using srrg_core::Float5Image;
  using srrg_core::FloatImage;
  using srrg_core::IntImage;
  using srrg_core::UnsignedCharImage;
  using srrg_core::Cloud3D;
  
  typedef std::vector<LevelParameters> LevelParametersVector;

  struct PyramidLevel {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    PyramidLevel(int rows_=0, int cols_=0) {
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
    int rows;
    int cols;
    Eigen::Matrix3f camera_matrix;
    FloatImage depth;
    FloatImage gray;
    Float3Image normals;
    UnsignedCharImage mask;
    Float5Image full;
    Float5Image full_derivative_r;
    Float5Image full_derivative_c;
    Cloud3D cloud;
  };

  typedef std::vector<PyramidLevel, Eigen::aligned_allocator<PyramidLevel> > PyramidLevelVector;
  
  class PyramidCalculator {

  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    enum FilterPolicy { Ignore, Suppress, Clamp };

    // c_tors
    PyramidCalculator();
    PyramidCalculator(const Eigen::Matrix3f& K);
    // d_tors
    ~PyramidCalculator() {}

    inline void setDebug(const bool debug) { _debug = debug; }

    // set
    inline void setCameraMatrix(const Eigen::Matrix3f& K_) { _K = K_; _k_vec_computed=false;}
    
    inline void setRowsCols(const int rows, const int cols) {
      _rows = rows;
      _cols = cols;
      _k_vec_computed=false;
    }

    void setImages(const srrg_core::RawDepthImage& depth_image,
		   const srrg_core::RGBImage& rgb_image);
    
    
    // get
    inline Eigen::Matrix3f K() { return _K; }
    inline LevelParametersVector levelParameters() {
      return _level_parameter_vector;
    }
    inline PyramidLevelVector& pyramidLevels() {return _pyramid_levels;}
    
    // do stuff
    void addLevelParameter(const int scale, const int iterations);
    
    inline void addLevelParameter(const LevelParametersVector& l_p_v) {
      _level_parameter_vector = l_p_v;
    }
 
    void prepareContainers();
    void compute();
  
    inline  bool valid() const {
      return _rows > 0 && _cols > 0 && _k_vec_computed;
    }

 
    inline void setNormalCrossRegionSize(int region) {_normal_cross_region_size=region;}
    inline void setNormalBlurRegionSize(int region) {_normal_blur_region_size=region;}

    inline int normalCrossRegionSize() const {return _normal_cross_region_size;}
    inline int normalBlurRegionSize() const {return _normal_blur_region_size;}
    inline void setMinMaxDepth(float min_depth, float max_depth) {
      _min_depth=min_depth;
      _max_depth=max_depth;
    }

    inline void setMaxNormalEndpointDistance(float med) { _max_normal_endpoint_distance=med; }
    inline float maxNormalEndpointDistance() const { _max_normal_endpoint_distance; }

    inline void setDerivativeFilteringThresholds(float intensity, float depth, float normals) {
      _intensity_derivative_threshold=intensity;
      _depth_derivative_threshold=depth;
      _normals_derivative_threshold=normals;
    }

    inline void setDerivativeFilteringPolicies(FilterPolicy intensity,
					       FilterPolicy depth,
					       FilterPolicy normals){
      _intensity_policy=intensity;
      _depth_policy=depth;
      _normals_policy=normals;
    }
					       
  private:
    void checkImageSizes(const srrg_core::RawDepthImage& depth_image,
			  const srrg_core::RGBImage& rgb_image);

    void filterDerivatives(PyramidLevel& level);
    
    PyramidLevelVector _pyramid_levels;
    Eigen::Matrix3f _K = Eigen::Matrix3f::Identity();  // camera_matrix
    int _rows = 0;
    int _cols = 0;
    srrg_core::RawDepthImage _raw_depth_image;
    srrg_core::FloatImage _depth_image;
    srrg_core::FloatImage _gray_image;
    srrg_core::UnsignedCharImage _mask_image;

    bool _k_vec_computed = false;
    Float3Image _direction_vectors_image;
    std::vector<Float3Image> _direction_vectors_pyramid;

    LevelParametersVector _level_parameter_vector;
    bool _debug = false;
    int _normal_cross_region_size;
    int _normal_blur_region_size;
    float _min_depth, _max_depth;
    float _max_normal_endpoint_distance;

    // derivatives filtering
    float _intensity_derivative_threshold;
    float _depth_derivative_threshold;
    float _normals_derivative_threshold;
    FilterPolicy _intensity_policy;
    FilterPolicy _depth_policy;
    FilterPolicy _normals_policy;
  };
}
