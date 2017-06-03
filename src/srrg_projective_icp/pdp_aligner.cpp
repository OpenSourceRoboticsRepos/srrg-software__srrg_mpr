#include "pdp_aligner.h"

#include <srrg_image_utils/depth_utils.h>
#include <srrg_system_utils/system_utils.h>

#include <thread>
#include <vector>

namespace srrg_projective_icp {

  using srrg_nicp::ProjectiveAligner;
  using srrg_core::Cloud;
  using srrg_nicp::shrinkDepth;

  PDPAligner::PDPAligner(const PDPProjector::Ptr pdp_projector_ptr,
			 bool show_solver_images)
    : ProjectiveAligner(pdp_projector_ptr.get()),
      _projector_shared_ptr(pdp_projector_ptr) {
    _solver = new PDPSolver(show_solver_images);
    _solver->setMaxError(.001);
    _solver->setDamping(100);
    _iterations = 100;

    _level_parameters.clear();
  }

  PDPAligner::~PDPAligner() {}

  void PDPAligner::setMovingImages(const RawDepthImage& moving_depth,
				   const RGBImage& moving_color) {
    _moving_cloud = Cloud();
    _projector->unproject(_moving_cloud, moving_depth, moving_color);
  }

  void PDPAligner::setStaticImages(const RawDepthImage& static_depth,
				   const RGBImage& static_color) {
    _static_cloud = Cloud();
    _projector->unproject(_static_cloud, static_depth, static_color);
  }

  void PDPAligner::setCurrentModel(const srrg_core::Cloud* cloud) {
    _moving_cloud = *cloud;
  }

  void PDPAligner::setReferenceModel(const srrg_core::Cloud* cloud) {
    _static_cloud = *cloud;
  }


  void shrinkOnIndices(Cloud& cloud,
		       IntImage& indices){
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

 
  
  void PDPAligner::align(const Eigen::Isometry3f& initial_guess,
			 const srrg_core::Matrix6f& initial_guess_information) {
    int rows = _projector->imageRows();
    int cols = _projector->imageCols();

    if (initial_guess_information == Matrix6f::Zero()) {
      _solver->setT(initial_guess);
    } else {
      _solver->setT(initial_guess, initial_guess_information);
    }
    callTriggers(BaseAligner::Initialized);


    std::cerr << "parameters: " << _level_parameters.size() << std::endl;
  
    // generate cloud pyramids
    Cloud* static_clouds[_level_parameters.size()];
    Cloud* moving_clouds[_level_parameters.size()];
  
    Cloud static_pruned_cloud = _static_cloud;
    Cloud moving_pruned_cloud = _moving_cloud;
    PDPSolver* pdp_solver=reinterpret_cast<PDPSolver*>(_solver);
    
    for (int level_idx=_level_parameters.size()-1; level_idx>=0; --level_idx) {
      const LevelParameters& level_param = _level_parameters[level_idx];
      _projector->pushState();
      float camera_scaling = 1. / level_param.scale;
      _projector->setImageSize(camera_scaling * rows, camera_scaling * cols);
      _projector->scaleCamera(camera_scaling);

      FloatImage zbuffer;
      IntImage indices;
      _projector->project(zbuffer, indices,
			  Eigen::Isometry3f::Identity(), moving_pruned_cloud);
      shrinkOnIndices(moving_pruned_cloud, indices);
      _projector->popState();

      _projector->pushState(); // we double the resolution of the pyramid for static images
      camera_scaling = 1;//2. / level_param.scale;
      _projector->setImageSize(camera_scaling * rows, camera_scaling * cols);
      _projector->scaleCamera(camera_scaling);
      _projector->project(zbuffer, indices,
			  Eigen::Isometry3f::Identity(), static_pruned_cloud);
      shrinkOnIndices(static_pruned_cloud, indices);

      std::cerr << "level: " << level_idx
		<< "static_pts:" <<  static_pruned_cloud.size()
		<< "moving_pts:" <<  moving_pruned_cloud.size() << std:: endl;
      
      static_clouds[level_idx] = new Cloud(static_pruned_cloud);
      moving_clouds[level_idx] = new Cloud(moving_pruned_cloud);
      _projector->popState();
    }
    double alignment_time=srrg_core::getTime();
    double solver_total_time=0;
    double solver_total_math_time=0;
    double solver_total_fetch_time=0;
    for (int level_idx=0; level_idx<_level_parameters.size(); ++level_idx) {
      const LevelParameters& level_param = _level_parameters[level_idx];
      Cloud static_pruned_cloud = _static_cloud;
      Cloud moving_pruned_cloud = _moving_cloud;
      float camera_scaling = 1. / level_param.scale;
      _projector->pushState();
      _projector->setImageSize(camera_scaling * rows, camera_scaling * cols);
      _projector->scaleCamera(camera_scaling);

      Cloud* static_pruned_cloud_ptr=static_clouds[level_idx];
      Cloud* moving_pruned_cloud_ptr=moving_clouds[level_idx];

      pdp_solver->setProjector(reinterpret_cast<const PDPProjector*>(_projector)); 
      _solver->setStaticModel(static_pruned_cloud_ptr);
      _solver->setMovingModel(moving_pruned_cloud_ptr);
    
      int iteration = 0;
      float old_error = 1e8f;
      float diff = 1e8f;
      bool converged = false;
      while (iteration < level_param.iterations/* &&!converged*/ ) {
	iteration++;
	diff = fabs(_solver->error() - old_error);
	converged = diff < _threshold;
	old_error = _solver->error();
	callTriggers(BaseAligner::Iteration);
	double solver_iteration_time=srrg_core::getTime();
	_solver->oneRound();
	solver_iteration_time=srrg_core::getTime()-solver_iteration_time;
	solver_total_fetch_time += pdp_solver->_time_fetch;
	solver_total_math_time += pdp_solver->_time_math;
	solver_total_time+=solver_iteration_time;
	callTriggers(BaseAligner::Optimization);
      }
      fprintf(
	      stderr,
	      "[INFO]: scale: 1/%d\titers: %d\tdelta error: %f\tconverge: '%s'\n",
	      level_param.scale, iteration, diff, converged ? "true" : "false");
      _projector->popState();

      // blast clouds (thanks bartola)
      delete static_pruned_cloud_ptr;
      delete moving_pruned_cloud_ptr;
    }
    alignment_time = srrg_core::getTime() - alignment_time;
    std::cerr << "alignment [rectal] " << alignment_time << std::endl;
    std::cerr << "solver    [total] " << solver_total_time << std::endl; //
    std::cerr << "solver    [math] " << solver_total_math_time << std::endl; // 
    std::cerr << "solver    [fetch] " << solver_total_fetch_time << std::endl; // 
    _prev_transform = _solver->T();

  }

  void PDPAligner::addLevelParam(const LevelParameters& level_param) {
    _level_parameters.push_back(level_param);
  }

}  // namespace srrg_projective_icp
