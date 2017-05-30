#pragma once
#include <iostream>
#include <vector>
#include <srrg_nicp/pinhole_projector.h>
#include <srrg_core_map/pinhole_camera_info.h>

#include "pyramid_calculator.h"

namespace srrg_projective_icp {

  using srrg_core::Cloud;
  typedef std::vector<Cloud*> CloudsVector;
  using srrg_nicp::PinholeProjector;
  using srrg_core::IntImage;
  using srrg_core_map::PinholeCameraInfo;
  
  class CloudSparsifier {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  public:
    CloudSparsifier();
    ~CloudSparsifier(){}

    //set
    inline void setLevelParametersVector(const LevelParametersVector& lvp){
      _level_parameters_vector = lvp;
    }
    inline void setCameraMatrixVector(const CameraMatrixVector& cmv){
      _K_vec = cmv;
    }
    inline void setCloud(const Cloud& cloud_){
      _cloud = cloud_;
    }
    inline void setCameraMatrix(const Eigen::Matrix3f& camera_matrix_) {
      _camera_matrix = camera_matrix_;
    }
    inline void setRowsCols(const int rows, const int cols) {
      _rows = rows;
      _cols = cols;
    }
    
    //get
    inline CloudsVector cloudsVector(){return _clouds_vector;}
    
    //du stuff
    void shrinkOnIndices(Cloud& cloud, IntImage& indices);
    void prepareContainers();
    void compute();

    
  private:
    Cloud _cloud;
    LevelParametersVector _level_parameters_vector;
    CameraMatrixVector _K_vec;
    CloudsVector _clouds_vector;
    bool _preparation_done;
    Eigen::Matrix3f _camera_matrix;
    int _rows;
    int _cols;
    
    PinholeProjector* _projector;
    PinholeCameraInfo* _camera_info;
  };
  

}
