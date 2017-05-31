#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <srrg_nicp/base_aligner.h>
#include <srrg_nicp_tracker/base_triggers.h>
#include <srrg_nicp_tracker/multi_tracker.h>
#include <srrg_nicp_tracker_viewers/tracker_viewer.h>
#include <srrg_system_utils/system_utils.h>
#include <srrg_txt_io/message_reader.h>
#include <srrg_txt_io/message_timestamp_synchronizer.h>
#include <srrg_txt_io/message_writer.h>
#include <srrg_txt_io/pinhole_image_message.h>
#include <srrg_txt_io/spherical_image_message.h>
#include <srrg_txt_io/static_transform_tree.h>

#include <srrg_core_map/pinhole_camera_info.h>
#include <srrg_nicp/pinhole_projector.h>

#include <iostream>
#include <vector>

#include "srrg_projective_icp/cloud_sparsifier.h"
#include "srrg_projective_icp/pyramid_calculator.h"
#include "srrg_projective_icp/minimal_solver.h"

using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;
using srrg_nicp::PinholeProjector;
using srrg_core_map::PinholeCameraInfo;
using srrg_core::Cloud;

const char* banner[] = {
    "\n\nUsage:   "
    "\n",
    "Example:   ", "Options:\n", "------------------------------------------\n",
    "-t <string>                 depth image topic name, as in the txtio file",
    "-rgbt <string>              rgb image topic name, as in the txtio file",
    "-h                          this help\n", 0};

int main(int argc, char** argv) {
  std::string depth_topic = "";
  std::string rgb_topic = "";
  std::string filename = "";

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
  pyramid_calculator.addLevelParameter(2, 1);
  pyramid_calculator.addLevelParameter(4, 1);
  pyramid_calculator.addLevelParameter(8, 1);
  pyramid_calculator.addLevelParameter(16, 1);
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
  solver.setDamping(100);
  
  bool pyramid_and_sparsifier_init = false;

  /// Stats
  double start_time = srrg_core::getTime();
  int number_of_frames_current_window = 0;
  const double measurement_interval_seconds = 2.0;

  MessageReader reader;
  reader.open(filename);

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
      pyramid_calculator.setImages(&depth_image, &rgb_image);
      pyramid_calculator.compute();
      // get data
      const Float5ImageVector& full_image_vector = pyramid_calculator.fullImageVector();
      const Float5ImageVector& full_image_derivative_row_vector = pyramid_calculator.fullImageDerivativeRowVector();
      const Float5ImageVector& full_image_derivative_col_vector = pyramid_calculator.fullImageDerivativeColVector();
      const CameraMatrixVector& k_vec = pyramid_calculator.cameraMatrixVector();
      
      // compute a test on CloudSparsifier
      Cloud cloud;
      projector->unproject(cloud, depth_image);
      Vector6f test_v;
      test_v << 0.05f, 0.05f, 0.f, 0.f, 0.f, 0.f;
      const Eigen::Isometry3f test_T = v2t(Vector6f(test_v));
      cloud.transformInPlace(test_T);
      cloud_sparsifier.setCloud(cloud);
      cloud_sparsifier.compute();
      // get data
      const CloudsVector& clouds_ptr_vector = cloud_sparsifier.cloudsVector();

      if(full_image_vector.size() != full_image_derivative_col_vector.size() ||
	 full_image_vector.size() != full_image_derivative_row_vector.size() ||
	 full_image_vector.size() != clouds_ptr_vector.size())
	throw std::runtime_error("size mismatch between Float5ImageVectors AND/OR CloudsVector");
      
      CameraMatrixVector::const_iterator k_it = k_vec.begin();
      int idx = 0;
      for(; k_it != k_vec.end(); ++k_it, ++idx) {

	solver.setCameraMatrix(*k_it);
	solver.setFullImage(full_image_vector[idx]);
	solver.setDerivativeRows(full_image_derivative_row_vector[idx]);
	solver.setDerivativeCols(full_image_derivative_col_vector[idx]);
	solver.setCloud(*clouds_ptr_vector[idx]);

	solver.compute();
	const Eigen::Isometry3f& T = solver.T();
	std::cerr << t2v(T).transpose() << std::endl;
	
      }
      
      ++number_of_frames_current_window;
    }

    // show timing stats
    const double total_duration_seconds_current =
        srrg_core::getTime() - start_time;
    if (total_duration_seconds_current > measurement_interval_seconds) {
      printf("current fps: %5.2f\n", (double)number_of_frames_current_window /
                                         total_duration_seconds_current);
      number_of_frames_current_window = 0;
      start_time = srrg_core::getTime();
    }
  }

  return 0;
}
