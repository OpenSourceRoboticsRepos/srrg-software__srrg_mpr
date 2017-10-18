#pragma once
#include <limits>
#include <iostream>
#include "mpr_pyramid.h"
#include "srrg_types/vector_2d.h"

namespace srrg_mpr {

  using srrg_core::RichPoint3D;
  using srrg_core::Matrix6f;
  using srrg_core::Vector6f;
  using srrg_core::Vec5f;
  typedef Eigen::Matrix<float, 5, 1> Vector5f;
  typedef Eigen::Matrix<float, 2, 6> Matrix2_6f;
  typedef Eigen::Matrix<float, 5, 6> Matrix5_6f;
  typedef Eigen::Matrix<float, 5, 2> Matrix5_2f;


  // MPRSolver: this class implements a least squares solver
  //            for Photometric error minimization. 
  class MPRSolver {

    using Cloud=srrg_core::Cloud3D;
    struct WorkspaceEntry;

  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

    struct Config {
      float damping                  = 1.;
      float omega_intensity          = 1.;
      float omega_depth              = 1.;
      float omega_normals            = 1.;
      float depth_error_rejection_threshold    = 0.25;
      float kernel_chi_threshold     = 1.;
      bool verbose                   = false;
    };

    enum PointStatusFlag {
      Good=0x00,
      Outside=0x1,
      DepthOutOfRange=0x2,
      Masked=0x3,
      Occluded=0x4,
      DepthError=0x5,
      Invalid=0x7
    };
    
    static const int _num_point_states=8;

    struct PointStatus {
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW
      Vector5f error;
      float chi;
      PointStatusFlag flag;
    };

    typedef std::vector<PointStatus, Eigen::aligned_allocator<PointStatus> > PointStatusVector;

    MPRSolver();
    ~MPRSolver() {}

    void setPyramidLevel(const MPRPyramidLevel& pyramid_level);

    void setCloud(const Cloud& cloud);
    
    inline Eigen::Isometry3f T() { return _T; }

    cv::Mat getErrorImage(MPRPyramidLevel::ChannelType type) const;
    cv::Mat getTiledErrorImage() const;
    
    inline void setT(const Eigen::Isometry3f T_=Eigen::Isometry3f::Identity()) { _T = T_; }

    //! status of each individual point
    const PointStatusVector& pointStates() const {return _point_states;}
    inline float totalChi() const  {return _total_chi;}
    inline int numInliers() const {return _num_inliers;}
    const int* measurementStatesStats() const {return _point_states_stats;}

    inline double timeLinearize() const { return _time_linearize; }
    inline double timeProjections() const { return _time_projections; }

    void compute();

    inline const Config& constConfig() const {return _config;}

    inline Config& mutableConfig()  {return _config;}


  protected:
    void linearize();

    // this one performs the occlusion check
    // using  az buffer, and caching some quantities
    // that will be used later on to compute the jacobian

    void computeProjections();
    PointStatusFlag errorAndJacobian(Vector5f& error,
				     Matrix5_6f& jacobian,
				     const WorkspaceEntry& entry);
    void updateStats();
    void checkCompute();
  private:
    // the config;
    Config _config;

    // input
    const MPRPyramidLevel* _level_ptr;
    const srrg_core::Cloud3D* _cloud;

    // transform
    Eigen::Isometry3f _T;

    // these temporaries are set by the level
    int _rows;
    int _cols;
    Eigen::Matrix3f _camera_matrix;
    MPRPyramidLevel::CameraType _camera_type;
    Eigen::Matrix3f _sensor_offset_rotation_inverse;
    Eigen::Isometry3f _sensor_offset_inverse;
    float _min_depth;
    float _max_depth;

    // these temporaries are set before compute(), from the config;
    float _omega_intensity_sqrt;
    float _omega_depth_sqrt;
    float _omega_normals_sqrt;

    srrg_core::Matrix3_6f _J_icp; // cached quantity to speed up jacobian calculation

    // matrix and vectors for quadratic problem
    Matrix6f _H;
    Vector6f _b;

    // timers
    double _time_linearize;
    double _time_projections;



    // statistics
    int _point_states_stats[_num_point_states];
    float _total_chi;
    int _num_inliers;

    // what happened to each point in the cloud
    PointStatusVector _point_states;

    /*workspace part to handle occlusions*/
    struct WorkspaceEntry {
      EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
      WorkspaceEntry(const int index=-1,
		     const float intensity=0.f,
		     const float depth=std::numeric_limits<float>::max(),
		     const Eigen::Vector3f& point = Eigen::Vector3f::Zero(),
		     const Eigen::Vector3f& normal = Eigen::Vector3f::Zero(),
		     const Eigen::Vector3f& camera_point = Eigen::Vector3f::Zero(),
		     const Eigen::Vector2f& image_point = Eigen::Vector2f::Zero()) {
	this->index=index;
	this->depth=depth;
	this->intensity=intensity;
	this->point=point;
	this->normal=normal;
	this->camera_point=camera_point;
	this->image_point=image_point;
      }

      // sugar
      Vector5f  prediction() const {
	Vector5f pred;
	pred << intensity, depth, normal[0], normal[1], normal[2];
	return pred;
      }

      int index; //< index of projected point
      float intensity; //< intensity
      float depth; //< depth
      Eigen::Vector3f point; //< point after applying transform
      Eigen::Vector3f normal; //< normal after applying transform

      //! on pinhole cameras the following is point in camera coords before hom division
      //! on spherical cameras the following is the point in polar coordinates
      Eigen::Vector3f camera_point; 

      Eigen::Vector2f image_point; //< point in image coords
    };

    typedef srrg_core::Vector2D <WorkspaceEntry, Eigen::aligned_allocator<WorkspaceEntry> >
      Workspace;

    Workspace _workspace;
  };

}
