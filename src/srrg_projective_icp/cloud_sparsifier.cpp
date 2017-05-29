#include "cloud_sparsifier.h"

namespace srrg_projective_icp {

  CloudSparsifier::CloudSparsifier() {
    _preparation_done = false;
    _projector = 0;
  }

  void CloudSparsifier::prepareContainers() {
    if(_preparation_done)
      return;
    if(!_level_parameters_vector.size() || !_cloud.size())
      throw std::runtime_error("bring us the baby, and wipe out your debt");

    _projector = new PinholeProjector();
    _clouds_vector.resize(_level_parameters_vector.size());
    _preparation_done = true;
    
  }

  void CloudSparsifier::shrinkOnIndices(Cloud& cloud, IntImage& indices) {
    int k=0;
    std::sort((int*)indices.data, (int*) (indices.data + indices.rows*indices.cols));
    for(int r=0; r < indices.rows; ++r){
      const int* index_ptr = indices.ptr<int>(r);
      for(int c=0; c< indices.cols; ++c, ++index_ptr){
	const int idx = *index_ptr;
	if (idx<0)
	  continue;
	cloud[k] = cloud[idx];
	k++;
      }      
    }
    cloud.resize(k);
  }
  
  void CloudSparsifier::compute() {
    prepareContainers();

    CloudsVector::iterator cloud_vec_it = _clouds_vector.begin();
    LevelParametersVector::iterator lev_par_it = _level_parameters_vector.begin();
    CameraMatrixVector::iterator k_it = _K_vec.begin();
    for(; cloud_vec_it != _clouds_vector.end(); ++cloud_vec_it, ++lev_par_it, ++k_it) {
      const Eigen::Matrix3f& scaledK = (*k_it);
      //      _projector->setK(scaledK);
      // a cameraInfo is needed
      
    }   
  }
  
}
