#include <yaml-cpp/yaml.h>
#include "srrg_system_utils/system_utils.h"
#include "srrg_projective_icp/pdp_aligner.h"
#include "srrg_projective_icp/pdp_projector.h"
#include "srrg_projective_icp/pdp_tracker.h"
#include "srrg_nicp/camera_info_manager.h"
#include "srrg_core_map/pinhole_camera_info.h"
#include "srrg_image_utils/depth_utils.h"
#include <tr1/memory>

namespace srrg_projective_icp {
  
using std::string;
using std::unique_ptr;
using srrg_nicp::ProjectiveAligner;
using srrg_nicp_tracker::Tracker;
using srrg_projective_icp::Config;
using namespace srrg_core;
  using namespace srrg_nicp;
  using namespace srrg_core_map;
  
PDPTracker::PDPTracker(PDPAligner::Ptr aligner_ptr,
                       PDPProjector::Ptr projector_ptr)
    : srrg_nicp_tracker::Tracker(aligner_ptr.get(), projector_ptr.get()),
      _aligner_ptr(aligner_ptr),
      _projector_ptr(projector_ptr) {
  _last_camera=0;
}

PDPTracker::UniquePtr PDPTracker::makeTracker(Config::Camera config) {
  PDPProjector::Ptr projector_ptr = PDPProjector::makeProjector(config);
  auto aligner_ptr = PDPAligner::Ptr(new PDPAligner(projector_ptr));
  aligner_ptr->addLevelParam(ProjectiveAligner::LevelParameters(8, 50));
  aligner_ptr->addLevelParam(ProjectiveAligner::LevelParameters(4, 50));
  aligner_ptr->addLevelParam(ProjectiveAligner::LevelParameters(2, 50));
  return PDPTracker::UniquePtr(new PDPTracker(aligner_ptr, projector_ptr));
}

PDPTracker::UniquePtr PDPTracker::makeTracker(const string& str_config) {
  return PDPTracker::makeTracker(Config::FromString(str_config));
}

PDPTracker::UniquePtr PDPTracker::fromConfigFile(
    const std::string& config_file) {
  if (config_file.empty()) {
    string msg = "config file '" + config_file + "' is invalid.";
    throw std::runtime_error(msg);
    return nullptr;
  }
  YAML::Node config = YAML::LoadFile(config_file);
  string camera_str = config["camera"].as<string>();
  float threshold = config["threshold"].as<float>();

  // initialize projector and aligner
  PDPProjector::Ptr projector_ptr =
      PDPProjector::makeProjector(Config::FromString(camera_str));
  auto aligner_ptr = PDPAligner::Ptr(new PDPAligner(projector_ptr));

  for (const auto node : config["levels"]) {
    int scale = node["scale"].as<int>();
    int iterations = node["iterations"].as<int>();
    fprintf(stderr, "[INFO]: adding level: scale = %d, iterations = %d\n",
            scale, iterations);
    aligner_ptr->addLevelParam(
        ProjectiveAligner::LevelParameters(scale, iterations));
  }

  fprintf(stderr, "[INFO]: setting delta error threshold: %f\n", threshold);
  aligner_ptr->setThreshold(threshold);
  return PDPTracker::UniquePtr(new PDPTracker(aligner_ptr, projector_ptr));
}

#ifdef __OVERRIDE_TRACKER__
  
  void PDPTracker::processFrame(const RawDepthImage& depth, 
			     const RGBImage& rgb, 
			     const Eigen::Matrix3f& K, 
			     float depth_scale, 
			     int seq, 
			     double timestamp,
			     const std::string& topic,
			     const std::string& frame_id,
			     const Eigen::Isometry3f& sensor_offset_, 
			     const Eigen::Isometry3f& odom_guess,
			     const Matrix6f& odom_info){
    using namespace std;
    _frame_count ++;
    if (_frame_skip && (_frame_count%_frame_skip))
      return;

    _last_seq = seq;
    _start_time  = getTime();
    //_last_K = K;
    _last_depth_scale = depth_scale;
    _last_topic = topic;
    _last_initial_guess = odom_guess;
    _last_timestamp = timestamp;
    
    Eigen::Matrix3f myK = K;
    _last_raw_rgb=RGBImage();
    if (_image_shrink>1) {
      srrg_nicp::shrinkRawDepth(_last_raw_depth, depth, _image_shrink);
      //myK.block<2,3>(0,0)*= (1./_image_shrink);
      if (rgb.rows && rgb.cols)
	cv::resize(rgb, _last_raw_rgb,  cv::Size(0,0), 1./_image_shrink, 1./_image_shrink, cv::INTER_LINEAR);
    } else {
      _last_raw_depth = depth;
      if (rgb.rows && rgb.cols)
	_last_raw_rgb = rgb;
    }
    
    BaseCameraInfo* cam = _cameras.getCamera(topic);
    bool new_camera = false;
    if (! cam) {
      cam=new PinholeCameraInfo(topic, frame_id, myK, sensor_offset_, depth_scale);
      _cameras.addCamera(cam);
      new_camera = true;
    } 
    _last_camera = cam;
    _last_camera_offset = cam->offset();
    if (new_camera)
      callTriggers(NEW_CAMERA_ADDED);

    std::tr1::shared_ptr<BaseCameraInfo> internal_camera(cam->scale(1./_image_shrink));
    
    if (depth.cols == 0 && depth.rows == 0)
      return;

    _current.clear();

    _make_cloud_time = getTime();
    // build the cloud from the image
    
    _projector->setImageSize(_last_raw_depth.rows, _last_raw_depth.cols);
    _projector->setCameraInfo(internal_camera.get());
    _projector->setRawDepthScale(_last_depth_scale);
    _projector->unproject(_current, _last_raw_depth, _last_raw_rgb);
    _temp_current=_current;
    
   _current_time = getTime();

    _make_cloud_time = getTime() - _make_cloud_time;
    callTriggers(NEW_FRAME_CREATED);

    // make it sparse if necessary
    if (_current_voxelize_density>0){
      _current.voxelize(_current_voxelize_density);
    }
          
    _track_broken = false;
    // if it is not the first cloud, do the work
    if (_reference_good ) {
      Eigen::Isometry3f odom_delta;
      if (odom_info.norm()<1e-3)
      	odom_delta = _aligner->T(); // if no odometry use a motion model
      else
	odom_delta = (_last_odom.inverse()*odom_guess).inverse();
      
      
      if (! new_camera) {
	// registration
	_alignment_time = getTime();
	_aligner->setReferenceModel(&_current);
	{
	  ProjectiveAligner* pal= dynamic_cast<ProjectiveAligner*>(_aligner);
	  if(pal)
	    if (pal->projector().supportsCameraInfo(internal_camera.get())) {
	      pal->projector().setCameraInfo(internal_camera.get());
	    } else {
	      cerr << "warning, unsupported camera info in tracker" << endl;
	    }
	}
	_aligner->setCurrentModel(&_reference);
	_aligner->align(odom_delta, odom_info);
	//cerr << "igi" << endl;
	//cerr << odom_info << endl;

	_alignment_time = getTime() - _alignment_time;
	_current_time = getTime();
	callTriggers(ALIGNMENT_DONE);
	updateInformation();

        

	_validate_time = getTime();
	// see if the track is broken by doing some reprojections anc omparing the images
	_reference.transformInPlace(_aligner->T());
	reprojectBoth(_last_raw_depth.rows, _last_raw_depth.cols, _merging_gain);
	computeTrackBroken();
	_validate_time = getTime() - _validate_time;

	_current_time = getTime();
	if (_track_broken) {
	  cerr << "BROKEN" << endl;
	  callTriggers(TRACK_BROKEN);
	} else {
	  callTriggers(TRACK_GOOD);
	}
      } else {
	// on a new camera we construct a global tracking frame, stitching the cameras
	_aligner->solver()->setT(odom_delta);
	_current.transformInPlace(odom_delta.inverse());
	_reference.add(_current); 
      }

      if (!_track_broken) {
	_global_transform = _global_transform*_aligner->T().inverse();
	if (_merging_enabled) {
	  _merge_time = getTime();
	  srrg_nicp::merge(_ref_buffer, _ref_indices, _reference, 
			   _cur_buffer, _cur_indices, _current, 
			   _merging_distance);
	  _merge_time = getTime() - _merge_time;
	}

	_tail_time = getTime();
	//Eigen::Isometry3f iso=_aligner->T();
	//_reference.transformInPlace(iso);
	_tail_time = getTime() - _tail_time;
	computeChanges();
      }
    }
    _current=_temp_current;
    callTriggers(TRACKING_DONE);
    
    if (! _reference_good) {
      _reference = _temp_current;
      _reference_good=true;
      _current_time = getTime();
      callTriggers(REFERENCE_FRAME_RESET);
    }
    _reference_offset = _last_camera_offset;

    _current_time = getTime();
    callTriggers(PROCESSING_DONE);
    _last_odom = odom_guess;

    if (_track_broken) // if something goes wrong we reset the aligner
      _aligner->solver()->setT(Eigen::Isometry3f::Identity());
  }						

#endif
  
}  // namespace srrg_projective_icp
