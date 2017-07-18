#include <yaml-cpp/yaml.h>
#include "srrg_system_utils/system_utils.h"
#include "srrg_types/cloud_3d.h"
#include "srrg_image_utils/depth_utils.h"
#include "srrg_messages/pinhole_image_message.h"
#include "srrg_messages/spherical_image_message.h"
#include "srrg_messages/message_timestamp_synchronizer.h"
#include "srrg_messages/message_reader.h"
#include "srrg_messages/message_writer.h"
#include "srrg_projective_icp/pdp_pyramid_generator.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/pdp_utils.h"
#include "srrg_projective_icp/pdp_tracker.h"
#include "srrg_boss/serializer.h"

#include <iomanip>

//uncomment for timing stats
#define __PROFILE__

using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;
typedef std::map<std::string, PDPTracker::Config> StringPDPTrackerConfigMap;

StringPDPTrackerConfigMap configs;

void initConfigs() {
  PDPTracker::Config c_base;

  c_base.pyramid.min_depth=.3;
  c_base.pyramid.max_depth=10;

  PDPTracker::Config c_320x240=c_base;
  c_320x240.pyramid.scales.push_back(std::make_pair(2,2));
  c_320x240.levels_iterations.push_back(3);
  c_320x240.pyramid.scales.push_back(std::make_pair(4,4));
  c_320x240.levels_iterations.push_back(30);

  configs.insert(std::make_pair("320x240", c_320x240));

  PDPTracker::Config c_640x480=c_base;
  c_640x480.pyramid.scales.push_back(std::make_pair(4,4));
  c_640x480.levels_iterations.push_back(3);
  c_640x480.pyramid.scales.push_back(std::make_pair(8,8));
  c_640x480.levels_iterations.push_back(30);
  configs.insert(std::make_pair("640x480", c_640x480));

  PDPTracker::Config c_720x120_spherical;
  c_720x120_spherical.pyramid.camera_type = PDPPyramidLevel::Spherical;
  c_720x120_spherical.pyramid.normals_max_endpoint_distance=1.f;
  c_720x120_spherical.pyramid.normals_cross_region_range=2;
  c_720x120_spherical.pyramid.normals_blur_region_size=2;
  c_720x120_spherical.pyramid.min_depth = 1.5;
  c_720x120_spherical.pyramid.max_depth = 20;
  c_720x120_spherical.pyramid.scales.push_back(std::make_pair(2,2));
  c_720x120_spherical.levels_iterations.push_back(100);
  c_720x120_spherical.solver.omega_intensity = 0.; //default no intensity
  c_720x120_spherical.solver.depth_error_rejection_threshold = 3.f;
  c_720x120_spherical.solver.kernel_chi_threshold = .1;
  configs.insert(std::make_pair("720x120_spherical", c_720x120_spherical));

  PDPTracker::Config c_velodyne64;
  c_velodyne64.pyramid.camera_type = PDPPyramidLevel::Spherical;
  c_velodyne64.pyramid.normals_max_endpoint_distance=10.f;
  c_velodyne64.pyramid.normals_cross_region_range=2;
  c_velodyne64.pyramid.normals_blur_region_size=2;
  c_velodyne64.pyramid.min_depth = 1.5;
  c_velodyne64.pyramid.max_depth = 120.f;
  c_velodyne64.pyramid.scales.push_back(std::make_pair(2,10));
  c_velodyne64.levels_iterations.push_back(50);
  c_velodyne64.solver.omega_intensity = 0.; //default no intensity
  c_velodyne64.solver.depth_error_rejection_threshold = 10.f;
  c_velodyne64.solver.kernel_chi_threshold = .1;
  configs.insert(std::make_pair("velodyne64", c_velodyne64));
  
}

void printConfigs() {
  cerr << "available configs" << endl;
  for (auto it: configs) {
    cerr << it.first << endl;
  }
  cerr << endl;
}
const char* banner[] = {
    "\n\nUsage:   "
    "\n",
    "Example:   ", "Options:\n", "------------------------------------------\n",
    "-t <string>                 depth image topic name, as in the txtio file",
    "-rgbt <string>              rgb image topic name, as in the txtio file",
    "-camera-type <string>       camera type [pinhole, spherical] (default "
    "pinhole)",
    "-o <string>                 output dump file with odometry computed by "
    "projective_icp",
    "-eval<string>               output dump file with odometry in evaluation ",
    "format",
    "-stream-check    <flag>     enable stream checking on seq numbers",
    "-verbose         <flag>     if set it talks",
    "-nkf             <flag>     suppress writing non keyframes",
    "-list-configs               displays the configs and terminates",
    "-config          <string>   selects a config from the list",
    "-omega-intensity <float>    set omega for intensity channel (default 1.f)",
    "-omega-depth     <float>    set omega for intensity channel (default 1.f)",
    "-omega-normals   <float>    set omega for normals channel (default 1.f)",
    "-keyframe-trans  <float>    set the trans between keyframes (default "
    "0.1f)",
    "-keyframe-rot    <float>    set the rota between keyframes  (default "
    "0.1f)",
    "-omega-normals   <float>    set omega for normals channel (default 1.f)",
    "-h                          this help\n", 0};

int main(int argc, char** argv) {
  std::string depth_topic = "";
  std::string rgb_topic = "";
  std::string filename = "";
  std::string output_filename = "";
  std::string evaluation_filename = "";
  std::ofstream evaluation_file;
  bool evaluate = false;
  bool verbose = false;
  bool stream_check = false;

  std::vector<std::string> depth_topics;
  std::vector<std::string> rgb_topics;
  float omega_intensity=1.f;
  float omega_depth=1.f;
  float omega_normals=1.f;
  float keyframe_trans = 0.1f;
  float keyframe_rot = 0.1f;
  bool suppress_non_keyframes = false;
    
  std::string config_name="720x120_spherical";

  initConfigs();

  int c = 1;
  while (c < argc) {
    if (!strcmp(argv[c], "-h")) {
      printBanner(banner);
      return 1;
    } else if (!strcmp(argv[c], "-list-configs")) {
      printConfigs();
      return 1;
    } else if (!strcmp(argv[c], "-t")) {
      c++;
      depth_topic = argv[c];
      depth_topics.push_back(depth_topic);
    } else if (!strcmp(argv[c], "-rgbt")) {
      c++;
      rgb_topic = argv[c];
      rgb_topics.push_back(rgb_topic);
    } else if (!strcmp(argv[c], "-o")) {
      c++;
      output_filename = argv[c];
    } else if (!strcmp(argv[c], "-eval")) {
      c++;
      evaluation_filename = argv[c];
      evaluate = true;
    } else if (!strcmp(argv[c], "-config")) {
      c++;
      config_name = argv[c];
    } else if (!strcmp(argv[c], "-omega-depth")) {
      c++;
      omega_depth=atof(argv[c]);
    } else if (!strcmp(argv[c], "-omega-intensity")) {
      c++;
      omega_intensity=atof(argv[c]);
    } else if (!strcmp(argv[c], "-omega-normals")) {
      c++;
      omega_normals=atof(argv[c]);
    } else if (!strcmp(argv[c], "-keyframe-trans")) {
      c++;
      keyframe_trans=atof(argv[c]);
    } else if (!strcmp(argv[c], "-keyframe-rot")) {
      c++;
      keyframe_rot=atof(argv[c]);
    } else if (!strcmp(argv[c], "-verbose")) {
      verbose = true;
    } else if (!strcmp(argv[c], "-nkf")) {
      suppress_non_keyframes = true;
    } else if (!strcmp(argv[c], "-stream-check")) {
      stream_check = true;
    } else {
      filename = argv[c];
    }
    c++;
  }

  // store evaluation in TUM format
  if(evaluate)
    evaluation_file.open(evaluation_filename);


  PDPTracker tracker;
  tracker.setup();

  auto config_it=configs.find(config_name);
  if (config_it==configs.end()){
    cerr << "config [" << config_name << "] not available"  << endl;
    return 0;
  }
    
  std::vector<int> level_iterations;
  tracker.mutableConfig()=config_it->second;
  

  tracker.mutableConfig().solver.omega_intensity = omega_intensity;
  tracker.mutableConfig().solver.omega_depth     = omega_depth;
  tracker.mutableConfig().solver.omega_normals   = omega_normals;
  tracker.mutableConfig().keyframe_max_translation = keyframe_trans;
  tracker.mutableConfig().keyframe_max_rotation = keyframe_rot;
  tracker.mutableConfig().verbose = verbose;
  
  /// Stats
  int number_of_frames_current_window = 0;

  MessageReader reader;
  reader.open(filename);

  MessageWriter writer;
  bool writing = false;
  if (!output_filename.empty()) {
    writer.open(output_filename);
    writing = true;
  }

  // The transform
  Eigen::Isometry3f odom;
  odom.setIdentity();

  RGBImage rgb_image;
  RawDepthImage depth_image;
  
  int skip=1;
  int count = 0;
  bool pyramid_init=false;

  double time_pyramid_cumulative = 0;
  double time_linearize_cumulative = 0;

  double time_projections_cumulative = 0;
  int max_dropped_frames=3;

  int num_keyframes = 0;
  
  Eigen::Isometry3f previous_odom;
  previous_odom.setIdentity();

  std::vector<PDPStats, Eigen::aligned_allocator<PDPStats> > stats_history;
  int seq = -1;
  while (reader.good()) {

    BaseMessage* msg = reader.readMessage();
    if (!msg) { continue; }
    SphericalImageMessage* spherical_msg = dynamic_cast<SphericalImageMessage*>(msg);
    if (!spherical_msg) {
      delete msg;
      continue;
    }

    count++;
    if (count<skip){
      continue;
    }
    
    
    if (stream_check && seq > -1 && ( spherical_msg->seq()<seq+skip || spherical_msg->seq()>seq+max_dropped_frames )) {
      cerr << "frame error detected" << endl;
      cerr << "expected seq: "<< seq+1 << " received seq: " << spherical_msg->seq();
      continue;
    }
    seq = spherical_msg->seq();
    
    Eigen::Isometry3f odom = spherical_msg->odometry();
    
    spherical_msg->image().copyTo(depth_image);
    int rows = depth_image.rows;
    int cols = depth_image.cols;
    rgb_image.create(rows, cols); //black image
    rgb_image = cv::Vec3b(0,0,0);

    Eigen::Matrix3f K;
    convertCameraMatrix(K, spherical_msg->cameraMatrix(), /*rows*/0, cols);

    double time_frame = getTime();
    
    if (!pyramid_init) {
      // set camera matrix, rows, cols
      const int rows = rgb_image.rows;
      const int cols = rgb_image.cols;
      cerr << "initializing pyramid: " << rows << "x" << cols <<endl;
      tracker.mutableConfig().pyramid.rows=rows;
      tracker.mutableConfig().pyramid.cols=cols;
      tracker.mutableConfig().pyramid.camera_matrix=K;
      cerr << "rows: " << tracker.mutableConfig().pyramid.rows << endl;
      cerr << "cols: " << tracker.mutableConfig().pyramid.cols << endl;
      cerr << "K:    " << tracker.mutableConfig().pyramid.camera_matrix << endl;
      cerr << "pyramid initialized" << endl;
      pyramid_init = true;
    }


    tracker.setImages(depth_image, rgb_image);
    
    // //from lower resolution to higher
    std::ostringstream line_stream;
    line_stream << "**********************************************************\n";
    line_stream << "FRAME: " << number_of_frames_current_window << endl;

    tracker.setRelativeMotionGuess(previous_odom.inverse() * odom);
    tracker.compute();
    previous_odom = odom;

    const PDPStats& stats = tracker.stats();
    if (stats.is_keyframe){
      num_keyframes++;
    }
    line_stream << "keyframe num: " << num_keyframes << endl;

    for (int idx = stats.size() - 1; idx >= 0; --idx) {
      const PDPLevelStats& level_stats = stats[idx];
      const int num_iterations = level_stats.iterations.size();
      line_stream << "Level: " << " { num: " << idx << ", "
	          << "iter: " << num_iterations << ", "
		  << "points: " << level_stats.cloud_size << ", ";
      const PDPIterationStats& start_iteration_stats=*level_stats.iterations.begin();
      const PDPIterationStats& end_iteration_stats=*level_stats.iterations.rbegin();
      line_stream << "chi: [" << start_iteration_stats.chi << ", " << end_iteration_stats.chi <<"], ";
      line_stream << "inliers: [" << start_iteration_stats.num_inliers << ", " << end_iteration_stats.num_inliers <<"] }\n";
      
    }
    line_stream << "Timings: { ";
    line_stream << "pyramid : " << stats.time_pyramid << ", ";
    line_stream << "project : " << stats.timeProjections() << ", ";
    line_stream << "linearize : " << stats.timeLinearize() << "}\n";

    time_pyramid_cumulative += stats.time_pyramid;
    time_projections_cumulative += stats.timeProjections();
    time_linearize_cumulative += stats.timeLinearize();
    
    
    line_stream << "**********************************************************" << endl;
    cerr << line_stream.str() << endl;
    stats_history.push_back(stats);
 
    odom = tracker.globalT();

    ++number_of_frames_current_window;

    if (writing && (stats.is_keyframe || ! suppress_non_keyframes)) {
      
      spherical_msg->setOdometry(odom);
      writer.writeMessage(*spherical_msg);
    }
    if(evaluate) {
      evaluation_file << std::setprecision(std::numeric_limits<double>::digits10)
		      << spherical_msg->timestamp() << " ";
      evaluation_file << std::setprecision(std::numeric_limits<float>::digits10)
		      << t2vFull(odom).transpose() << endl;
    }

    
  }

#ifdef  __PROFILE__
  std::cerr <<  "number of frames: " << number_of_frames_current_window << endl << endl;
  std::cerr << "cumulative pyramid time: " <<
    time_pyramid_cumulative << endl;
  std::cerr << "cumulative projections time: " <<
    time_projections_cumulative << endl;
  std::cerr << "cumulative linearize time: " <<
    time_linearize_cumulative << endl;
#endif // __PROFILE__


  if (writing) {
    cerr
        << "\nIf you have 'srrg_nicp_tracker_gui' installed, you can visualize "
           "the output of the projective_icp reconstruction typing:\n"
        << "\n\t rosrun srrg_nicp_tracker_gui srrg_nicp_tracker_gui_app "
           "-config "
      "do_nothing -bpr 10 -aligner spherical -max_distance 120.0 -t "
        << depth_topic << " " << output_filename
        << endl
        << endl;

    std::string stats_filename = output_filename+"_stats.boss";
    cerr <<  "Writing the stats on file [" << stats_filename << "]" << endl;
    srrg_boss::Serializer ser;
    ser.setFilePath(stats_filename);
    for (size_t i=0; i<stats_history.size(); ++i) {
      ser.writeObject(stats_history[i]);
    }

  }

  return 0;
}
