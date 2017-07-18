#include <yaml-cpp/yaml.h>
#include "srrg_system_utils/system_utils.h"
#include "srrg_types/cloud_3d.h"
#include "srrg_image_utils/depth_utils.h"
#include "srrg_messages/pinhole_image_message.h"
#include "srrg_messages/message_timestamp_synchronizer.h"
#include "srrg_messages/message_reader.h"
#include "srrg_messages/message_writer.h"
#include "srrg_projective_icp/pdp_pyramid_generator.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/pdp_utils.h"
#include "srrg_projective_icp/pdp_aligner.h"

//uncomment for timing stats
#define __PROFILE__

using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;

const char* banner[] = {
    "\n\nUsage:   "
    "\n",
    "Example:   ", "Options:\n", "------------------------------------------\n",
    "-t <string>                 depth image topic name, as in the txtio file",
    "-rgbt <string>              rgb image topic name, as in the txtio file",
    "-o <string>                 output dump file with odometry computed by "
    "-omega-intensity <float>    set omega for intensity channel (default 1.f)"
    "-omega-depth     <float>    set omega for intensity channel (default 1.f)"
    "-omega-normals   <float>    set omega for normals channel (default 1.f)"
    "projective_icp",
    "-h                          this help\n", 0};


int main(int argc, char** argv) {
  std::string depth_topic = "";
  std::string rgb_topic = "";
  std::string filename = "";
  std::string output_filename = "";
  bool solver_verbosity = false;

  std::vector<std::string> depth_topics;
  std::vector<std::string> rgb_topics;
  float omega_intensity=1.f;
  float omega_depth=1.f;
  float omega_normals=1.f;

  int c = 1;
  while (c < argc) {
    if (!strcmp(argv[c], "-h")) {
      printBanner(banner);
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
    } else if (!strcmp(argv[c], "-omega-depth")) {
      c++;
      omega_depth=atof(argv[c]);
    } else if (!strcmp(argv[c], "-omega-intensity")) {
      c++;
      omega_intensity=atof(argv[c]);
    } else if (!strcmp(argv[c], "-omega-normals")) {
      c++;
      omega_normals=atof(argv[c]);
    } else if (!strcmp(argv[c], "-verbose")) {
      solver_verbosity = true;
    } else {
      filename = argv[c];
    }
    c++;
  }

  std::vector<MessageTimestampSynchronizer> synchronizers(depth_topics.size());
  for (size_t i = 0; i < depth_topics.size(); i++) {
    std::vector<string> depth_plus_rgb_topic;
    depth_plus_rgb_topic.push_back(depth_topics[i]);
    depth_plus_rgb_topic.push_back(rgb_topics[i]);
    synchronizers[i].setTopics(depth_plus_rgb_topic);
    synchronizers[i].setTimeInterval(0.03);
  }

  PDPAligner aligner;
  aligner.setup();
  
  std::vector<int> level_iterations;
  aligner.mutableConfig().pyramid.min_depth=.3;
  aligner.mutableConfig().pyramid.max_depth=10;

  aligner.mutableConfig().pyramid.scales.push_back(std::make_pair(4,4));
  aligner.mutableConfig().levels_iterations.push_back(10);
  
  aligner.mutableConfig().pyramid.scales.push_back(std::make_pair(8,8));
  aligner.mutableConfig().levels_iterations.push_back(50);

  /// Minimal Solver
  ///
  PDPSolver solver;
  aligner.mutableConfig().solver.omega_intensity = omega_intensity;
  aligner.mutableConfig().solver.omega_depth     = omega_depth;
  aligner.mutableConfig().solver.omega_normals   = omega_normals;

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

  RGBImage previous_rgb_image;
  RGBImage rgb_image;

  RawDepthImage previous_depth_image;
  RawDepthImage depth_image;
  
  int skip=1;
  int count = 0;
  bool pyramid_init=false;

  double time_pyramid_cumulative = 0;
  double time_linearize_cumulative = 0;

  double time_projections_cumulative = 0;
  while (reader.good()) {
        BaseMessage* msg = reader.readMessage();
    if (!msg) { continue; }
    BaseImageMessage* base_img = dynamic_cast<BaseImageMessage*>(msg);
    if (!base_img) {
      delete msg;
      continue;
    }
    synchronizers[0].putMessage(base_img);
    if (! synchronizers[0].messagesReady()) {
      continue;
    }
    count++;
    if (count<skip){
      synchronizers[0].reset();
      continue;
    }
    count =0;
    PinholeImageMessage *depth_msg = 0, *rgb_msg = 0;
    depth_msg =
      dynamic_cast<PinholeImageMessage*>(synchronizers[0].messages()[0].get());
    rgb_msg =
      dynamic_cast<PinholeImageMessage*>(synchronizers[0].messages()[1].get());

    if (!depth_msg || ! rgb_msg) {
      continue;
    }

    rgb_msg->image().copyTo(rgb_image);
    depth_msg->image().copyTo(depth_image);
    const Eigen::Matrix3f K = depth_msg->cameraMatrix();

    double time_frame = getTime();
    
    if (!pyramid_init) {
      // set camera matrix, rows, cols
      const int rows = rgb_image.rows;
      const int cols = rgb_image.cols;
      cerr << "initializing pyramid: " << rows << "x" << cols <<endl;
      aligner.mutableConfig().pyramid.rows=rows;
      aligner.mutableConfig().pyramid.cols=cols;
      aligner.mutableConfig().pyramid.camera_matrix=K;
      cerr << "pyramid initialized" << endl;
      pyramid_init = true;
    }

    if (previous_rgb_image.empty() || previous_depth_image.empty()){
      rgb_image.copyTo(previous_rgb_image);
      depth_image.copyTo(previous_depth_image);
      continue;
    }
    // cerr << "setting moving images "
    // 	 << previous_depth_image.rows << " " << previous_depth_image.cols << " "
    // 	 << previous_rgb_image.rows << " " << previous_rgb_image.cols << " " << endl;
    aligner.setMovingImages(previous_depth_image, previous_rgb_image);
    // cerr << "setting fixed images" 
    // 	 << depth_image.rows << " " << depth_image.cols << " "
    // 	 << rgb_image.rows << " " << rgb_image.cols << " " << endl;
    
    aligner.setFixedImages(depth_image, rgb_image);
    
    // //from lower resolution to higher
    std::ostringstream line_stream;
    line_stream << "**********************************************************\n";
    line_stream << "FRAME: " << number_of_frames_current_window << endl;

    aligner.compute();
    const PDPStats& stats = aligner.stats();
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


    const Eigen::Isometry3f& T = solver.T();
    odom = odom * T.inverse();

    ++number_of_frames_current_window;

    if (writing) {
      rgb_msg->setOdometry(odom);
      depth_msg->setOdometry(odom);
      writer.writeMessage(*rgb_msg);
      writer.writeMessage(*depth_msg);
    }
    rgb_image.copyTo(previous_rgb_image);
    depth_image.copyTo(previous_depth_image);
    synchronizers[0].reset();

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
           "do_nothing -bpr 10 -t "
        << depth_topic << " -rgbt " << rgb_topic << " " << output_filename
        << endl
        << endl;

  }

  return 0;
}
