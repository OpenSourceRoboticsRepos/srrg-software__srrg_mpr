#pragma once
#include <iostream>
#include <vector>
#include <srrg_nicp/pinhole_projector.h>

#include "pyramid_calculator.h"

namespace srrg_projective_icp {

  using srrg_core::Cloud;
  typedef std::vector<Cloud*> CloudsVector;
  using srrg_nicp::PinholeProjector;
  using srrg_core::IntImage;
  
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
    
    PinholeProjector* _projector;
  };
  

}
