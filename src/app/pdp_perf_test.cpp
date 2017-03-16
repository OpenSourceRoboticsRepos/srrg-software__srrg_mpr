#include "srrg_projective_icp/pdp_aligner.h"
#include "srrg_projective_icp/pdp_defs.h"
#include "srrg_projective_icp/pdp_projector.h"
#include "srrg_projective_icp/points_utils.h"
#include "srrg_projective_icp/timer.h"
#include "srrg_projective_icp/utils.h"

#include "opencv2/imgproc/imgproc.hpp"
#include <srrg_core_map/cloud.h>
#include <srrg_core_map/pinhole_camera_info.h>
#include <srrg_nicp/pinhole_projector.h>

using namespace std;
using namespace srrg_projective_icp;
using namespace srrg_nicp;
using namespace srrg_core_map;
using Timer = time_utils::Timer;

const char *banner[] = {
    " pdp_real_solver depth1.pgm color1.png depth2.pgm color2.png",
    " move the observer with [i,j,k,l]",
    " x key to trigger one optimization round", " ESC to quit", 0};

int main(int argc, char **argv) {
  if (argc < 2 || !strcmp(argv[1], "-h")) {
    printBanner(banner);
    return 0;
  }

  cv::Mat ref_depth_image = cv::imread(argv[1], CV_LOAD_IMAGE_UNCHANGED);
  cv::Mat ref_color_image = cv::imread(argv[2], 1);
  cv::Mat curr_depth_image = cv::imread(argv[3], CV_LOAD_IMAGE_UNCHANGED);
  cv::Mat curr_color_image = cv::imread(argv[4], 1);

  // TUM use factor of 5000 to scale depth images. We use 1000. Here we account
  // for this by scaling accordingly.
  ref_depth_image /= 5;
  curr_depth_image /= 5;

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

  auto projector_ptr = PDPProjector::Ptr(new PDPProjector);
  PinholeCameraInfo *base_camera_info =
      new PinholeCameraInfo("camera", "camera_frame", camera_matrix);

  projector_ptr->setCameraInfo(base_camera_info);
  projector_ptr->setImageSize(rows, cols);

  bool show_images = false;
  auto aligner = PDPAligner(projector_ptr, show_images);
  aligner.setMovingImages(ref_depth_image, ref_color_image);
  aligner.setStaticImages(curr_depth_image, curr_color_image);
  Timer timer;
  aligner.align();
  fprintf(stderr, "aligner took %lu ms\n", timer.measure(Timer::Units::Milli));
  return 0;
}
