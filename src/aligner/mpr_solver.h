#pragma once

//srrg_core
#include <srrg_types/vector_2d.h>
#include <srrg_types/defs.h>

//srrg_mpr
#include <types/parameters.h>
#include <pyramid/mpr_pyramid.h>
#include <utils/mpr_utils.h>
#include "mpr_solver_entry.hpp"

#include <iostream>
#include <limits>


namespace srrg_mpr {

  using srrg_core::RichPoint3D;
  using srrg_core::Matrix6f;
  using srrg_core::Vector6f;
  using srrg_core::Vector5f;
  using srrg_core::Matrix2_6f;
  using srrg_core::Matrix5_2f;
  using srrg_core::Matrix5_6f;
  using srrg_core::Vec5f;
  
  // MPRSolver: this class does the LS photometric black magic
  class MPRSolver {
    using Cloud = srrg_core::Cloud3D;

  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    static const int _num_point_states = 8;

    struct PointStatus {
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
      Vector5f _error;
      float _chi;
      PointStatusFlag _flag;
    };

    typedef std::vector<PointStatus,
                        Eigen::aligned_allocator<PointStatus> > PointStatusVector;

    MPRSolver(SolverParameters* parameters_);
    ~MPRSolver() {}

    // set methods
    void setPyramidLevel(const MPRPyramidLevel& pyramid_level);
    void setCloud(const Cloud& cloud);
    inline void setT(const Eigen::Isometry3f T_ = Eigen::Isometry3f::Identity()) {
      _T = T_;
    }

    // get methods
    inline Eigen::Isometry3f T() { return _T; }
    inline float totalChi() const { return _total_chi; }
    inline int numInliers() const { return _num_inliers; }
    inline double timeLinearize() const { return _time_linearize; }
    inline double timeProjections() const { return _time_projections; }
    const int* measurementStatesStats() const { return _point_states_stats; }
    inline const SolverParameters& constConfig() const { return *_parameters; }
    const PointStatusVector& pointStates() const { return _point_states; }
    cv::Mat getErrorImage(ChannelType type) const;
    cv::Mat getTiledErrorImage() const;

    void compute();

  protected:
    // compute the pieces needed for the minimization
    void linearize();
    // error and Jacobian computation
    PointStatusFlag errorAndJacobian(Vector5f& error,
                                     Matrix5_6f& jacobian,
                                     const SolverEntry& entry);
    // this one performs the occlusion check
    void computeProjections();
    // update convergence/timing stats
    void updateStats();
    // check Solver state before the compute call
    void checkCompute();

  private:
    SolverParameters* _parameters; 

    const MPRPyramidLevel* _level_ptr;  // input Pyramid Level
    const srrg_core::Cloud3D* _cloud;   // input Cloud

    Eigen::Isometry3f _T;  // output Transform

    int _rows;         // Pyramid Level rows
    int _cols;         // Pyramid Level cols
    float _min_depth;  // Pyramid Level min depth
    float _max_depth;  // Pyramid Level max depth
    Eigen::Matrix3f   _sensor_offset_rotation_inverse;  // Pyramid Level sensor rotation inverse
    Eigen::Isometry3f _sensor_offset_inverse;           // Pyramid Level sensor offset inverse
    Eigen::Matrix3f   _camera_matrix;                   // Pyramid Level camera matrix
    CameraType _camera_type;           // Pyramid Level camera type

    float _omega_intensity_sqrt;  // Config omega intensity
    float _omega_depth_sqrt;      // Config omega depth
    float _omega_normals_sqrt;    // Config omega normals

    srrg_core::Matrix3_6f _J_icp;  // cached quantity to speed up J computation

    Matrix6f _H;  // 'Hessian' matrix for linear solution
    Vector6f _b;  // residual vector for linear solution

    double _time_linearize;                      // Stats: linearizing time
    double _time_projections;                    // Stats: projection time
    int _point_states_stats[_num_point_states];  // Stats: number of points
    float _total_chi;                            // Stats: total chi
    int _num_inliers;                            // Stats: number of inliers

    PointStatusVector _point_states;  // Stats: stat for each point of the cloud

    SolverEntries _solver_entries;    // vector2d of solverEntry
  };
}
