#pragma once
#include "pdp_pyramid_generator.h"
#include "pdp_solver.h"
#include "pdp_stats.h"
#include "pdp_aligner.h"

namespace srrg_projective_icp {
  using namespace std;
  
  typedef std::vector<PDPSolver, Eigen::aligned_allocator<PDPSolver> > PDPSolverVector;
  
  class PDPTracker : public PDPAligner  {
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    virtual void setImages(const srrg_core::RawDepthImage& raw_depth,
				 const srrg_core::RGBImage& raw_rgb);

    void setGlobalT(const Eigen::Isometry3f& global_T) {_global_T=global_T;}
    const Eigen::Isometry3f& globalT() const {return _global_T;}

    virtual void compute() override;

  protected:
    Eigen::Isometry3f _global_T = Eigen::Isometry3f::Identity();
    
  };
  
}
