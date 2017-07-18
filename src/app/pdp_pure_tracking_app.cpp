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

#include <iomanip>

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
    "projective_icp",
    "-eval <string>              output dump file with odometry in evaluation "
    "format",
    "-omega-intensity <float>    set omega for intensity channel (default 1.f)",
    "-omega-depth     <float>    set omega for intensity channel (default 1.f)",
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
    } else if (!strcmp(argv[c], "-eval")) {
      c++;
      evaluation_filename = argv[c];
      evaluate = true;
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

  // store evaluation in TUM format
  if(evaluate)
    evaluation_file.open(evaluation_filename);

  std::vector<MessageTimestampSynchronizer> synchronizers(depth_topics.size());
  for (size_t i = 0; i < depth_topics.size(); i++) {
    std::vector<string> depth_plus_rgb_topic;
    depth_plus_rgb_topic.push_back(depth_topics[i]);
    depth_plus_rgb_topic.push_back(rgb_topics[i]);
    synchronizers[i].setTopics(depth_plus_rgb_topic);
    synchronizers[i].setTimeInterval(0.03);
  }

  /// Pyramid Calculator
  ///
  PDPPyramidGenerator pdp_pyramid_generator;

  std::vector<int> level_iterations;
  pdp_pyramid_generator.mutableConfig().min_depth=.3;
  pdp_pyramid_generator.mutableConfig().max_depth=10;

  pdp_pyramid_generator.mutableConfig().scales.push_back(std::make_pair(4,4));
  level_iterations.push_back(10);

  pdp_pyramid_generator.mutableConfig().scales.push_back(std::make_pair(8,8));
  level_iterations.push_back(50);

  /// Minimal Solver
  ///
  PDPSolver solver;
  solver.mutableConfig().omega_intensity = omega_intensity;
  solver.mutableConfig().omega_depth     = omega_depth;
  solver.mutableConfig().omega_normals   = omega_normals;

  bool pyramid_init = false;

  /// Stats
  double start_time = srrg_core::getTime();
  int number_of_frames_current_window = 0;
  const double measurement_interval_seconds = 2.0;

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

  // The Cloud and pyramid
  PDPPyramidLevelVector previous_pyramid;

  int skip=1;
  int count = 0;

  double time_pyramid_cumulative = 0;
  double time_projections_cumulative = 0;
  double time_linearize_cumulative = 0;
  double time_frame_cumulative = 0;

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

    RGBImage rgb_image;
    RawDepthImage depth_image;
    rgb_msg->image().copyTo(rgb_image);
    depth_msg->image().copyTo(depth_image);
    const Eigen::Matrix3f K = depth_msg->cameraMatrix();

    double time_frame = getTime();

    if (!pyramid_init) {
      // set camera matrix, rows, cols
      const int rows = rgb_image.rows;
      const int cols = rgb_image.cols;
      cerr << "initializing pyramid: " << rows << "x" << cols <<endl;
      pdp_pyramid_generator.mutableConfig().rows=rows;
      pdp_pyramid_generator.mutableConfig().cols=cols;
      pdp_pyramid_generator.mutableConfig().camera_matrix=K;
      cerr << "pyramid initialized" << endl;
      pyramid_init = true;
    }

    double time_pyramid_frame = getTime();
    // compute a test on PDPPyramidGenerator
    pdp_pyramid_generator.setImages(depth_image, rgb_image);
    pdp_pyramid_generator.compute();

    if (!previous_pyramid.size()){
      previous_pyramid=pdp_pyramid_generator.pyramid();
      cerr << "first frame created" << endl;
      continue;
    }
    time_pyramid_frame = getTime() - time_pyramid_frame;


    const PDPPyramid& pyramid_levels=pdp_pyramid_generator.pyramid();

    solver.setT();

    // //from lower resolution to higher
    std::ostringstream line_stream;
    line_stream << "**********************************************************\n";
    line_stream << "FRAME: " << number_of_frames_current_window << endl;

    double time_linearize_frame = 0;
    double time_projections_frame = 0;

    for (int idx = pyramid_levels.size() - 1; idx >= 0; --idx) {
      int num_iterations=level_iterations[idx];

      line_stream << "Level: " << " { num: " << idx << ", "
	          << "iter: " << num_iterations << ", "
		  << "points: " << previous_pyramid[idx].cloud.size() << ", ";
      const PDPPyramidLevel& pyr=pyramid_levels[idx];
      solver.setPyramidLevel(pyr);
      solver.setCloud(previous_pyramid[idx].cloud);
      for (size_t i = 0; i < num_iterations; ++i) {
	solver.compute();

	time_projections_frame+=solver.timeProjections();
	time_linearize_frame+=solver.timeLinearize();



	if (i==0 || i == num_iterations-1) {
	  line_stream << "chi: " << solver.totalChi() << ", ";
	  line_stream << "inl: " << solver.numInliers() << ", ";
	}
      }
      line_stream << "}, \n";
    }

    time_projections_cumulative += time_projections_frame;
    time_linearize_cumulative += time_linearize_frame;
    time_pyramid_cumulative += time_pyramid_frame;

    time_frame  =
      getTime() - time_frame;
    time_frame_cumulative += time_frame;


    line_stream << "Timings: { ";
    line_stream << "pyramid : " << time_pyramid_frame << ", ";
    line_stream << "project : " << time_projections_frame << ", ";
    line_stream << "linearize : " << time_linearize_frame << "},";
    line_stream << " total : " << time_frame << " \n";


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
    if(evaluate) {
      evaluation_file << std::setprecision(std::numeric_limits<double>::digits10)
		      << rgb_msg->timestamp() << " ";
      evaluation_file << std::setprecision(std::numeric_limits<float>::digits10)
		      << t2vFull(odom).transpose() << endl;
    }

    synchronizers[0].reset();

    previous_pyramid=pyramid_levels;


  }

#ifdef  __PROFILE__
  std::cerr <<  "number of frames: " << number_of_frames_current_window << endl << endl;
  std::cerr << "cumulative pyramid time: " <<
    time_pyramid_cumulative << endl;
  std::cerr << "cumulative projections time: " <<
    time_projections_cumulative << endl;
  std::cerr << "cumulative linearize time: " <<
    time_linearize_cumulative << endl;
  std::cerr << "cumulative solver time: " <<
    time_frame_cumulative << endl;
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
