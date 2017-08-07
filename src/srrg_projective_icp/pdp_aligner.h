#pragma once
#include "pdp_stats.h"
#include "pdp_pyramid_generator.h"
#include "pdp_solver.h"
namespace srrg_projective_icp {
  using namespace std;
  
  typedef std::vector<PDPSolver, Eigen::aligned_allocator<PDPSolver> > PDPSolverVector;
  
  class PDPAligner  {
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    
      struct Config {
      std::vector<int> levels_iterations;
      int hysteresis_size = 3;
      PDPPyramidGenerator::Config pyramid;
      PDPSolver::Config solver;
    };

    // this has to be called explicitly after construction
    virtual void setup();

    virtual ~PDPAligner();
    
    
    Config& mutableConfig();
    
    const Config& constConfig() const;

    inline const int numLevels() const {return constConfig().levels_iterations.size(); }

    virtual void setFixedImages(const srrg_core::RawDepthImage& raw_depth,
				const srrg_core::RGBImage& raw_rgb); 

    virtual void setMovingImages(const srrg_core::RawDepthImage& raw_depth,
				 const srrg_core::RGBImage& raw_rgb);

    
    inline const Eigen::Isometry3f& T() const {return _T;}

    //! this sets the workspace based on the configuration
    virtual void init();
    
    virtual void compute();

    inline const PDPStats& stats() const {return _stats;}

    PDPPyramid _fixed_pyramid;
    PDPPyramid _moving_pyramid;  

  protected:
    // constructs a pyramid in the generator, using raw_depth and raw rgb images
    const PDPPyramid&  buildPyramid(const srrg_core::RawDepthImage& raw_depth,
				    const srrg_core::RGBImage& raw_rgb);

    // performs the alignment, of moving vs fixed using _T as initial guess
    // result in _T
    void align(const PDPPyramid& fixed_pyramid, const PDPPyramid& moving_pyramid);

    Config* _config_ptr = nullptr; // instantiated with the setup()
    PDPStats _stats;
    PDPPyramidGenerator _pyramid_generator;
    std::vector<PDPSolver>  _solvers;

    srrg_core::RGBImage _rgb_fixed_raw;
    srrg_core::RGBImage _rgb_moving_raw;

    srrg_core::RawDepthImage _depth_fixed_raw;
    srrg_core::RawDepthImage _depth_moving_raw;

    bool _is_ready= false;
    Eigen::Isometry3f _T = Eigen::Isometry3f::Identity();
    double _time_pyramid;
    double _time_projections;
    double _time_linearize;

    float _best_chi;
    Eigen::Isometry3f _best_T;
    std::vector<bool> _higher_chi;

  };
  
}
