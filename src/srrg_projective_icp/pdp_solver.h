#pragma once
#include <limits>
#include <iostream>
#include "pdp_pyramid.h"
#include "srrg_types/vector_2d.h"

namespace srrg_projective_icp {

  using srrg_core::RichPoint3D;
  typedef Eigen::Matrix<float, 5, 1> Vector5f;
  typedef Eigen::Matrix<float, 2, 6> Matrix2_6f;
  typedef Eigen::Matrix<float, 5, 6> Matrix5_6f;
  typedef Eigen::Matrix<float, 5, 2> Matrix5_2f;
  using srrg_core::Matrix6f;
  using srrg_core::Vector6f;
  using srrg_core::Vec5f;


  class PDPSolver {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    using Cloud=srrg_core::Cloud3D;
    struct WorkspaceEntry;
  public:

    enum PointStatus {
      Good=0x00,
      Outside=0x1,
      DepthOutOfRange=0x2,
      Masked=0x3,
      Occluded=0x4,
      DepthError=0x5,
      Invalid=0x7
    };

    static const int _num_point_states=8;
  
    PDPSolver();
    ~PDPSolver() {}
    inline int rows() const { return _rows; }
    inline int cols() const { return _cols; }

    void setPyramidLevel(const PDPPyramidLevel& pyramid_level);
  
    inline void setCloud(const Cloud& cloud) {
      _cloud = cloud;
      _point_states.resize(cloud.size());
      _point_errors.resize(cloud.size());
    }
  
    inline void setMinMaxDepth(const float& min_depth, const float& max_depth) {
      _min_depth = min_depth;
      _max_depth = max_depth;
    }
  
    inline void setDamping(const float& damping) { _damping = damping; }
    inline void setVerbosity(bool verbosity) {_verbose = verbosity;}
    inline void setChannelErrorGeneration() {_generate_error_image = true;}

    void setOmegas(const float& intensity,
		   const float& depth,
		   const float& normal);
  
    inline Eigen::Isometry3f T() { return _T; }

    inline Float5Image channelErrorImage() {
      if(!_generate_error_image)
	throw std::runtime_error(
				 "...maybe before you should generate the images...wtf\n");
      return _channel_error_image;
    }

    inline void setT(const Eigen::Isometry3f T_=Eigen::Isometry3f::Identity()) {
      _T = T_;
    }

    inline float totalError() const  {return _total_error;}
    inline float numInliers() const {return _num_inliers;}

    
    //! status of each individual point
    const std::vector<PointStatus>& pointStates() const {return _point_states;}
    const std::vector<float>& pointErrors() const {return _point_errors;}


    const int* measurementStatesStats() const {return _point_states_stats;}
  
    inline double timeLinearize() const { return _time_linearize; }
    inline double timeProjections() const { return _time_projections; }

    void compute();


  protected:
    void linearize();

    // this one performs the occlusion check
    // using  az buffer, and caching some quantities
    // that will be used later on to compute the jacobian
  
    void computeProjections();
    PointStatus errorAndJacobian(Vector5f& error,
				 Matrix5_6f& jacobian,
				 const WorkspaceEntry& entry);
    void updateStats();
  
    void checkCompute();
  private:
    Eigen::Isometry3f _T;

    int _rows;
    int _cols;
    Eigen::Matrix3f _camera_matrix;

    Matrix6f _H;
    Vector6f _b;

    float _max_depth;
    float _min_depth;
    float _damping;
    float _total_error;
    int _num_inliers;


    const PDPPyramidLevel* _level_ptr;
    srrg_core::Cloud3D _cloud;

    float _omega_intensity, _omega_intensity_sqrt;
    float _omega_depth, _omega_depth_sqrt;
    float _omega_normal, _omega_normal_sqrt;

    float _depth_error_threshold;
    float _max_chi_threshold;
    //debug vars
    bool _verbose;
    bool _generate_error_image;

    FloatImage _error_image;
    Float5Image _channel_error_image;
    double _time_linearize;
    double _time_projections;
    
  
    // what happened to each point in the cloud
    std::vector<PointStatus> _point_states;
    std::vector<float> _point_errors;

    // statistics 
    int _point_states_stats[_num_point_states];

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
      Eigen::Vector3f camera_point; //< point in camera coords before hom division
      Eigen::Vector2f image_point; //< point in image coords
    };

    typedef srrg_core::Vector2D <WorkspaceEntry, Eigen::aligned_allocator<WorkspaceEntry> >
    Workspace;

    Workspace _workspace;
  };

}
