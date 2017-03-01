#include "srrg_projective_icp/p3p_camera.h"
#include "srrg_projective_icp/pdp_aligner.h"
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

using namespace std;
using namespace srrg_projective_icp;
using namespace srrg_nicp;
using namespace srrg_core_map;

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

  cv::Mat ref_gray_image, curr_gray_image;
  cv::cvtColor(ref_color_image, ref_gray_image, CV_BGR2GRAY);
  cv::cvtColor(curr_color_image, curr_gray_image, CV_BGR2GRAY);

  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));
  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));
  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));
  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));

  cv::imshow("scaled loaded reference depth image", ref_depth_image * 10);
  cv::imshow("loaded reference color image", ref_color_image);
  cv::imshow("loaded reference gray image", ref_gray_image);
  cv::imshow("scaled loaded current depth image", curr_depth_image * 10);
  cv::imshow("loaded current color image", curr_color_image);
  cv::imshow("loaded current gray image", curr_gray_image);
  cv::waitKey(0);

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

  float scale_factor = 1;
  PDPAlignerViewer::scaleCamera(camera_matrix, rows, cols, scale_factor);

  // THIS IS ONLY FOR 3D VISUALIZATION
  PinholeProjector *projector_ptr = new PinholeProjector();
  PinholeCameraInfo *base_camera_info =
      new PinholeCameraInfo("camera", "camera_frame", camera_matrix);

  projector_ptr->setCameraInfo(base_camera_info);
  projector_ptr->setImageSize(rows, cols);

  Cloud *ref_cloud_ptr = new Cloud();
  Cloud *curr_cloud_ptr = new Cloud();
  projector_ptr->unproject(*ref_cloud_ptr, ref_depth_image, ref_color_image);
  projector_ptr->unproject(*curr_cloud_ptr, curr_depth_image, curr_color_image);

  std::list<Cloud *> clouds;
  clouds.push_back(ref_cloud_ptr);
  clouds.push_back(curr_cloud_ptr);

  QApplication app(argc, argv);
  PDPAlignerViewer viewer(rows, cols, camera_matrix, ref_depth_image,
                          ref_gray_image, curr_depth_image, curr_gray_image,
                          ref_cloud_ptr, curr_cloud_ptr);

  for (std::list<Cloud *>::iterator it = clouds.begin(); it != clouds.end();
       ++it) {
    viewer.addCloud(*it);
  }

  viewer.show();
  app.exec();

  return 0;
}
