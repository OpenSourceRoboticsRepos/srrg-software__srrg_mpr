#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <srrg_nicp/base_aligner.h>
#include <srrg_nicp_tracker/base_triggers.h>
#include <srrg_nicp_tracker/multi_tracker.h>
#include <srrg_nicp_tracker_viewers/tracker_viewer.h>
#include <srrg_system_utils/system_utils.h>
#include <srrg_messages/message_reader.h>
#include <srrg_messages/message_timestamp_synchronizer.h>
#include <srrg_messages/message_writer.h>
#include <srrg_messages/pinhole_image_message.h>
#include <srrg_messages/spherical_image_message.h>
#include <srrg_messages/static_transform_tree.h>

#include <srrg_types/pinhole_camera_info.h>
#include <srrg_nicp/pinhole_projector.h>

#include <iostream>
#include <vector>

#include "srrg_projective_icp/cloud_sparsifier.h"
#include "srrg_projective_icp/pyramid_calculator.h"
#include "srrg_projective_icp/minimal_solver.h"

//uncomment for timing stats
//#define __ANALE__

//uncomment for testing a cloud again itself
//#define __AGAINST_ITSELF__      

using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;
using srrg_nicp::PinholeProjector;
using srrg_core::PinholeCameraInfo;
using Cloud=srrg_core::Cloud3D;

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
    } else if (!strcmp(argv[c], "-verbose")) {      
      solver_verbosity = true;
    } else {
      filename = argv[c];
    }
    c++;
  }

  std::vector<MessageTimestampSynchronizer> synchronizers(depth_topics.size());
  if (rgb_topics.size() > 0) {
    for (size_t i = 0; i < depth_topics.size(); i++) {
      std::vector<string> depth_plus_rgb_topic;
      depth_plus_rgb_topic.push_back(depth_topics[i]);
      depth_plus_rgb_topic.push_back(rgb_topics[i]);
      synchronizers[i].setTopics(depth_plus_rgb_topic);
    }
  } else {
    for (size_t i = 0; i < depth_topics.size(); i++) {
      std::vector<string> depth_topic;
      depth_topic.push_back(depth_topics[i]);
      synchronizers[i].setTopics(depth_topic);
    }
  }

  /// Projector
  ///
  PinholeCameraInfo* camera_info = new PinholeCameraInfo();
  PinholeProjector* projector = new PinholeProjector();

  /// Pyramid Calculator
  ///
  PyramidCalculator pyramid_calculator;
  pyramid_calculator.setDebug(false);
  // add levels (scale, iterations)
  //pyramid_calculator.addLevelParameter(1, 10);
  pyramid_calculator.addLevelParameter(2, 20);
  pyramid_calculator.addLevelParameter(4, 50);
  pyramid_calculator.addLevelParameter(8, 50);
  
  //pyramid_calculator.addLevelParameter(1, 100);
  //  pyramid_calculator.addLevelParameter(2, 100);
  //  pyramid_calculator.addLevelParameter(4, 30);
  //pyramid_calculator.addLevelParameter(8, 30);  
  // pyramid_calculator.addLevelParameter(16, 1);
  const LevelParametersVector& level_parameter_vector =
      pyramid_calculator.levelParametersVector();

  /// Cloud Sparsifier
  ///
  CloudSparsifier cloud_sparsifier;
  cloud_sparsifier.setLevelParametersVector(level_parameter_vector);

  /// Minimal Solver
  ///
  MinimalSolver solver;
  solver.setMinMaxDepth(projector->minDistance(), projector->maxDistance());
  solver.setDamping(1);
  solver.setVerbosity(solver_verbosity);

  bool pyramid_and_sparsifier_init = false;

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

  // The Cloud
  Cloud cloud;

  
  while (reader.good()) {
    BaseMessage* msg = reader.readMessage();
    if (!msg) { continue; }
    BaseImageMessage* base_img = dynamic_cast<BaseImageMessage*>(msg);
    if (!base_img) { continue; }

    BaseImageMessage *base_depth_img = 0, *base_rgb_img = 0;
    for (MessageTimestampSynchronizer& synchronizer : synchronizers) {
      synchronizer.putMessage(base_img);
      if (synchronizer.messagesReady()) {
        base_depth_img =
            dynamic_cast<BaseImageMessage*>(synchronizer.messages()[0].get());
        if (synchronizer.messages().size() > 1) {
          base_rgb_img =
              dynamic_cast<BaseImageMessage*>(synchronizer.messages()[1].get());
        }
        break;
      }
    }
    if (!base_depth_img) { continue; }
    RGBImage rgb_image;
    if (base_rgb_img) { rgb_image = base_rgb_img->image(); }

    PinholeImageMessage* pinhole_depth_img =
        dynamic_cast<PinholeImageMessage*>(base_depth_img);

    if (pinhole_depth_img) {
      if (!pyramid_and_sparsifier_init) {
        // set camera matrix, rows, cols
        const Eigen::Matrix3f& K = pinhole_depth_img->cameraMatrix();
        const int rows = rgb_image.rows;
        const int cols = rgb_image.cols;
        // setup pyramid_calculator
        pyramid_calculator.setCameraMatrix(K);
        pyramid_calculator.setRowsCols(rows, cols);
        // setup cloud_sparsifier
        cloud_sparsifier.setCameraMatrix(K);
        cloud_sparsifier.setRowsCols(rows, cols);
        // setup projector
        camera_info->setCameraMatrix(K);
        projector->setCameraInfo(camera_info);

        pyramid_and_sparsifier_init = true;
      }

      // compute a test on PyramidCalculator
      RawDepthImage depth_image = pinhole_depth_img->image();
      pyramid_calculator.setImages(depth_image, rgb_image);
      pyramid_calculator.compute();
      // get data
      const Float5ImageVector& full_image_vector =
          pyramid_calculator.fullImageVector();
      const Float5ImageVector& full_image_derivative_row_vector =
          pyramid_calculator.fullImageDerivativeRowVector();
      const Float5ImageVector& full_image_derivative_col_vector =
          pyramid_calculator.fullImageDerivativeColVector();
      const CameraMatrixVector& k_vec = pyramid_calculator.cameraMatrixVector();

      cv::Mat gray_image;
      cv::cvtColor(rgb_image, gray_image, CV_RGB2GRAY);
      std::vector<cv::Mat> gray_array(3);
      gray_array[0] = gray_array[1] = gray_array[2] = gray_image;
      RGBImage gray_image_fuck; 
      cv::merge(gray_array, gray_image_fuck);

      
      
#ifndef __AGAINST_ITSELF__
      if(cloud.size() == 0){ // i.e. first image	
      	projector->unproject(cloud, depth_image, gray_image_fuck);
      	continue;
      }
#else
      // // compute new cloud (to be compared with next image)
      projector->unproject(cloud, depth_image, gray_image_fuck);
#endif //__AGAINST_ITSELF__
      
      // Vector6f minimal_t;
      // minimal_t << 0.f,0.f,0.f,0.f,0.f,0.f;
      // cloud.transformInPlace(v2t(minimal_t));

      cloud_sparsifier.setCloud(cloud);
      cloud_sparsifier.compute();
      // get data
      const CloudsVector& clouds_ptr_vector = cloud_sparsifier.cloudsVector();

      if (full_image_vector.size() != full_image_derivative_col_vector.size() ||
          full_image_vector.size() != full_image_derivative_row_vector.size() ||
          full_image_vector.size() != clouds_ptr_vector.size())
        throw std::runtime_error(
            "size mismatch between Float5ImageVectors AND/OR CloudsVector");

      // reset the Solver transform to identity() (since here we are testing 1
      // vs 1 data)
      solver.resetT();

      int idx = k_vec.size() - 1;
#ifdef __ANALE__
      double il_cazzo_solver_start_anale = getTime();
#endif // __ANALE__
      // //from lower resolution to higher
      for (; idx >= 0; --idx) {
        //cerr << "cloud size: " << clouds_ptr_vector[idx]->size() << endl;
	//cv::imshow("rgb_image",rgb_image);
	//cv::imshow("depth_image",depth_image*5);
        //	visualizeImages(full_image_vector[idx]);
#ifdef __VISUALIZE_INPUT__       
	Float5ImageVector& image_set = full_image_vector[idx];
	std::vector<cv::Mat> splitted_image_set;
	cv::split()
	
#endif //__VISUALIZE_INPUT__
	solver.setCameraMatrix(k_vec[idx]);
        solver.setFullImage(full_image_vector[idx]);
        solver.setDerivativeRows(full_image_derivative_row_vector[idx]);
        solver.setDerivativeCols(full_image_derivative_col_vector[idx]);
        solver.setCloud(*clouds_ptr_vector[idx]);
        for (size_t iteration = 0; iteration < level_parameter_vector[idx].iterations; ++iteration) {
	  // cerr << "[" << iteration << "/" << level_parameter_vector[idx].iterations << "]" << endl;
          solver.compute();
        }
      }

#ifdef  __ANALE__
      double il_cazzo_solver_total_anale =
          getTime() - il_cazzo_solver_start_anale;
      std::cerr << "il_cazzo_solver_total_anale: "
                << il_cazzo_solver_total_anale << " anale" << endl;
#endif // __ANALE__
      
      const Eigen::Isometry3f& T = solver.T();
      odom = odom * T.inverse();
      std::cerr << t2v(odom).transpose() << std::endl;

#ifndef __AGAINST_ITSELF__
      projector->unproject(cloud, depth_image, rgb_image);
#endif //__AGAINST_ITSELF__
      
      ++number_of_frames_current_window;
    }

    if (writing) {
      base_rgb_img->setOdometry(odom);
      pinhole_depth_img->setOdometry(odom);
      writer.writeMessage(*base_rgb_img);
      writer.writeMessage(*pinhole_depth_img);
    }

    // show timing stats
    const double total_duration_seconds_current =
        srrg_core::getTime() - start_time;
    if (total_duration_seconds_current > measurement_interval_seconds) {
      printf("\t\tcurrent fps: %5.2f\n",
             (double)number_of_frames_current_window /
                 total_duration_seconds_current);
      number_of_frames_current_window = 0;
      start_time = srrg_core::getTime();
    }
  }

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
