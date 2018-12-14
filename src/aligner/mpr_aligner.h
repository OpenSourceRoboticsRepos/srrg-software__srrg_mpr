#pragma once

//srrg_core
#include <srrg_system_utils/system_utils.h>

//srrg_mpr
#include <types/parameters.h>
#include <pyramid/mpr_pyramid_generator.h>
#include <utils/mpr_stats.h>
#include "mpr_solver.h"

namespace srrg_mpr {
  using namespace std;

  typedef std::vector<MPRSolver,
                      Eigen::aligned_allocator<MPRSolver> > MPRSolverVector;

  class MPRAligner {
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    MPRAligner(AlignerParameters* parameters_);
    virtual ~MPRAligner();

    const AlignerParameters& constParameters() const {return *_parameters;}
    inline const Eigen::Isometry3f& T() const { return _T; }

    //! this sets the workspace based on the configuration
    virtual void init();

    // performs the alignment, of moving vs fixed using _T as initial guess
    // result in _T
    void align(const MPRPyramid& fixed_pyramid, const MPRPyramid& moving_pyramid);

  private:

    AlignerParameters* _parameters;

    MPRSolverVector _solvers;

    Eigen::Isometry3f _T = Eigen::Isometry3f::Identity();

    float _best_chi;
    Eigen::Isometry3f _best_T;
    std::vector<bool> _higher_chi;
  };
}
