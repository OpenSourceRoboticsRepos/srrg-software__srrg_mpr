#include <yaml-cpp/yaml.h>
#include "srrg_system_utils/system_utils.h"
#include "srrg_types/cloud_3d.h"
#include "srrg_image_utils/depth_utils.h"
#include "srrg_messages/pinhole_image_message.h"
#include "srrg_messages/message_timestamp_synchronizer.h"
#include "srrg_messages/message_reader.h"
#include "srrg_messages/message_writer.h"
#include "srrg_projective_icp/pyramid_calculator.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/pdp_utils.h"



//uncomment for timing stats
#define __PROFILE__

using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;

void visualizeImages(const Float5Image& image) {
  std::vector<cv::Mat> splitted_img;
  cv::split(image, splitted_img);

  cv::imshow("channel #1", splitted_img[0]);
  cv::imshow("channel #2", splitted_img[1]);

  std::vector<cv::Mat> normal_splitted;
  normal_splitted.resize(3);
  normal_splitted[0] = splitted_img[2];
  normal_splitted[1] = splitted_img[3];
  normal_splitted[2] = splitted_img[4];
  cv::Mat normal_image;
  cv::merge(normal_splitted, normal_image);

  cv::imshow("channel #3~#5", normal_image);
  cv::waitKey(0);
}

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

  float min_depth=0.3;
  float max_depth=10;
    
  /// Pyramid Calculator
  ///
  PyramidCalculator pyramid_calculator;
  pyramid_calculator.setDebug(false);
  pyramid_calculator.setMinMaxDepth(min_depth, max_depth);
 
  
  //pyramid_calculator.addLevelParameter(2, 3);
  pyramid_calculator.addLevelParameter(4, 10);
  pyramid_calculator.addLevelParameter(8, 50);
  
  const LevelParametersVector& level_parameter_vector =
      pyramid_calculator.levelParameters();

  /// Minimal Solver
  ///
  PDPSolver solver;
  solver.setMinMaxDepth(min_depth, max_depth);
  solver.setDamping(1);
  solver.setVerbosity(solver_verbosity);
  solver.setOmegas(omega_intensity,
		   omega_depth,
		   omega_normals);
  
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
  PyramidLevelVector previous_pyramid;
  
  int skip=1;
  int count = 0;

#ifdef __PROFILE__
  double time_linearize_cumulative = 0;
  double time_solver_cumulative = 0;
  double time_pyramid_cumulative = 0;
  double time_jacobian_cumulative = 0;
#endif // __PROFILE__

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

    if (!pyramid_init) {
      // set camera matrix, rows, cols
      const int rows = rgb_image.rows;
      const int cols = rgb_image.cols;
      cerr << "initializing pyramid: " << rows << "x" << cols <<endl;
      pyramid_calculator.setRowsCols(rows, cols);
      pyramid_calculator.setCameraMatrix(K);
      cerr << "pyramid initialized" << endl;
      pyramid_init = true;
    }
    
#ifdef __PROFILE__
    double time_pyramid_frame = getTime();
#endif // __PROFILE__
    // compute a test on PyramidCalculator
    pyramid_calculator.setImages(depth_image, rgb_image);
    pyramid_calculator.compute();

    if (!previous_pyramid.size()){
      previous_pyramid=pyramid_calculator.pyramidLevels();
      cerr << "first frame created" << endl;
      continue;
    }
#ifdef  __PROFILE__
    time_pyramid_frame = getTime() - time_pyramid_frame;
    time_pyramid_cumulative += time_pyramid_frame;
#endif // __PROFILE__

      
    const PyramidLevelVector& pyramid_levels=pyramid_calculator.pyramidLevels();

    solver.setT();

#ifdef __PROFILE__
    double time_solver_frame = getTime();
#endif // __PROFILE__
    // //from lower resolution to higher
    std::ostringstream line_stream;
    line_stream << "**********************************************************\n";
    line_stream << "FRAME: " << number_of_frames_current_window << endl;
    for (int idx = pyramid_levels.size() - 1; idx >= 0; --idx) {
      int num_iterations=level_parameter_vector[idx].iterations;

      line_stream << "Level: " << " { num: " << idx << ", "
	          << "iter: " << num_iterations << ", "
		  << "points: " << previous_pyramid[idx].cloud.size() << ", ";
      const PyramidLevel& pyr=pyramid_levels[idx];
      solver.setCameraMatrix(pyr.camera_matrix);
      solver.setFullImage(pyr.full);
      solver.setDerivativeRows(pyr.full_derivative_r);
      solver.setDerivativeCols(pyr.full_derivative_c);
      solver.setMask(pyr.mask);
      solver.setCloud(previous_pyramid[idx].cloud);
      for (size_t i = 0; i < num_iterations; ++i) {
	solver.compute();
	time_jacobian_cumulative += solver.timeJacobian();
	time_linearize_cumulative += solver.timeLinearize();
	if (i==0 || i == num_iterations-1) {
	  line_stream << "chi: " << solver.totalError() << ", ";
	  line_stream << "inl: " << solver.numInliers();
	}
      }
      line_stream << "}, \n";
    }
#ifdef  __PROFILE__
    time_solver_frame  =
      getTime() - time_solver_frame;
    time_solver_cumulative += time_solver_frame;

    line_stream << "time_solver_frame: "
		<< time_solver_frame <<  "\n";
    line_stream << "time_pyramid_frame: "
		<< time_pyramid_frame  << "'\n";
#endif // __PROFILE__
    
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
    synchronizers[0].reset();

    previous_pyramid=pyramid_levels;


  }

#ifdef  __PROFILE__
  std::cerr <<  "number of frames: " << number_of_frames_current_window << endl << endl;
  std::cerr << "cumulative pyramid time: " <<
    time_pyramid_cumulative << endl;
  std::cerr << "cumulative jacobian time: " <<
    time_jacobian_cumulative << endl;
  std::cerr << "cumulative linearize time: " <<
    time_linearize_cumulative << endl;
  std::cerr << "cumulative solver time: " <<
    time_solver_cumulative << endl;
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
