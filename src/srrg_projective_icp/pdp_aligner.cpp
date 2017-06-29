#include "pdp_aligner.h"
#include "srrg_system_utils/system_utils.h"


namespace srrg_projective_icp {
  using srrg_core::getTime;
  using namespace std;

  PDPAligner::~PDPAligner() {}
  
  void PDPAligner::setFixedImages(const srrg_core::RawDepthImage& raw_depth,
			      const srrg_core::RGBImage& raw_rgb) {
    _depth_fixed_raw = raw_depth;
    _rgb_fixed_raw   = raw_rgb;
  }

  void PDPAligner::setMovingImages(const srrg_core::RawDepthImage& raw_depth,
			       const srrg_core::RGBImage& raw_rgb) {
    _depth_moving_raw     = raw_depth;
    _rgb_moving_raw       = raw_rgb;
  }

  void PDPAligner::setup() {
    if (_is_ready)
      return;
    const int num_levels=numLevels();
    if (!numLevels()) {
      throw std::runtime_error ("0 levels");
    }

    if( _config.pyramid.scales.size() != _config.levels_iterations.size()){
      throw std::runtime_error ("error level of the pyramids and size of level iterations mismatch");
    }
    _pyramid_generator.config()=_config.pyramid;
    
    cerr << "config: " << _pyramid_generator.config().rows << " " << _pyramid_generator.config().cols << endl;
    _solvers.resize(num_levels);
    _stats.resize(num_levels);
    for (int l=0; l<num_levels; l++){
      PDPLevelStats& level_stat=_stats[l];
      level_stat.iterations.resize(_config.levels_iterations[l]);
      _solvers[l].config()=_config.solver;
    }
    _is_ready=true;
  }

  // constructs a pyramid in the generator, using raw_depth and raw rgb images
  const PDPPyramid&  PDPAligner::buildPyramid(const srrg_core::RawDepthImage& raw_depth,
				  const srrg_core::RGBImage& raw_rgb) {
    _pyramid_generator.setImages(raw_depth, raw_rgb);
    _pyramid_generator.compute();
    return _pyramid_generator.pyramid();
  }
  

  // performs the alignment, of moving vs fixed using _T as initial guess
  // result in _T
  void PDPAligner::align(const PDPPyramid& fixed_pyramid,   const PDPPyramid& moving_pyramid) {
    double time_linearize     = 0;
    double time_projections   = 0;
    const int num_levels=_config.levels_iterations.size();
    for (int l=num_levels-1; l>=0; --l){
      PDPSolver& solver=_solvers[l];
      PDPLevelStats& level_stats = _stats[l];
      const PDPPyramidLevel& pyr = fixed_pyramid[l];
      const Cloud3D & cloud = moving_pyramid[l].cloud;
      level_stats.rows=pyr.rows;
      level_stats.cols=pyr.cols;
      level_stats.cloud_size=cloud.size();
      
      solver.setPyramidLevel(pyr);
      solver.setCloud(cloud);
      solver.setT(_T);
      const int level_iterations=_config.levels_iterations[l];
      for (int iteration=0; iteration< level_iterations; ++iteration){
	PDPIterationStats& iteration_stats = level_stats.iterations[iteration];
	solver.compute();
	iteration_stats.T=solver.T();
	iteration_stats.chi=solver.totalError();
	iteration_stats.num_inliers=solver.numInliers();

	time_projections+=solver.timeProjections();
	time_linearize+=solver.timeLinearize();
      }
      level_stats.time_projections = time_projections;
      level_stats.time_linearize   = time_linearize;
      
      _T=solver.T();
    }
    _stats.T=_T;
  }

  
  void PDPAligner::compute() {
    using namespace std;
    setup();
    // compute the pyramid of the moving image
    double time_pyramid=getTime();
    _moving_pyramid = buildPyramid(_depth_moving_raw, _rgb_moving_raw);
    _fixed_pyramid=buildPyramid(_depth_fixed_raw, _rgb_fixed_raw);
    time_pyramid=getTime()-time_pyramid;

    _stats.time_pyramid = time_pyramid;
    align(_fixed_pyramid, _moving_pyramid);
  }
  
}
