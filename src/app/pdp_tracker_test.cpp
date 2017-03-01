#include "srrg_projective_icp/pdp_tracker.h"
#include "srrg_projective_icp/p3p_camera.h"
#include "srrg_projective_icp/pdp_defs.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/points_utils.h"
#include "srrg_projective_icp/utils.h"
#include <assert.h>

#include "opencv2/imgproc/imgproc.hpp"
#include <qapplication.h>
#include <srrg_core_map/cloud.h>
#include <srrg_core_map/pinhole_camera_info.h>
#include <srrg_core_map_viewers/cloud_viewer.h>
#include <srrg_nicp/pinhole_projector.h>

#include <fstream>
#include <thread>

using namespace std;
using namespace srrg_projective_icp;
using namespace srrg_nicp;
using namespace srrg_core_map;

const char* banner[] = {"Read clouds from the file and track them. ",
                        " ESC to quit", 0};

int main(int argc, char** argv) {
  if (argc < 1 || !strcmp(argv[1], "-h")) {
    printBanner(banner);
    return 0;
  }

  string file_name = argv[1];
  ifstream in(file_name);

  vector<pair<string, string>> image_names;

  double dummy = 0.0;
  string color_image_name, depth_image_name;
  while (in >> dummy) {
    in >> color_image_name >> dummy >> depth_image_name;
    image_names.push_back(make_pair(color_image_name, depth_image_name));
  }

  // TUM use factor of 5000 to scale depth images. We use 1000. Here we account
  // for this by scaling accordingly.

  Eigen::Matrix3f camera_matrix;
  // TUM use 640 x 480 images.
  // clang-format off
  camera_matrix <<
    525.0, 0, 319.5,
    0, 525.0, 239.5,
    0, 0, 1;
  // clang-format on

  int cols = 640;
  int rows = 480;

  PDPProjector* projector_ptr = new PDPProjector();
  PinholeCameraInfo* base_camera_info =
      new PinholeCameraInfo("camera", "camera_frame", camera_matrix);

  projector_ptr->setCameraInfo(base_camera_info);

  float scale = 1.0f;
  projector_ptr->scaleCamera(scale);
  projector_ptr->setImageSize(scale * rows, scale * cols);

  QApplication app(argc, argv);

  PDPTracker tracker(projector_ptr, image_names);
  tracker.show();

  app.exec();

  return 0;
}
