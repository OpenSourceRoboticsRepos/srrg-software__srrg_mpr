
#include <assert.h>
#include <qapplication.h>
#include <srrg_core_map/cloud.h>
#include <srrg_core_map/pinhole_camera_info.h>
#include <srrg_core_map_viewers/cloud_viewer.h>
#include <srrg_nicp/pinhole_projector.h>

#include <yaml-cpp/yaml.h>

#include "srrg_projective_icp/opencv_utils.h"
#include "srrg_projective_icp/pdp_defs.h"
#include "srrg_projective_icp/pdp_projector.h"
#include "srrg_projective_icp/pdp_viewer.h"
#include "srrg_projective_icp/utils.h"

#include "tclap/CmdLine.h"

using namespace std;
using namespace srrg_projective_icp;
using namespace srrg_nicp;
using namespace srrg_core_map;
using srrg_nicp::BaseAligner;

int main(int argc, char** argv) {
  TCLAP::CmdLine cmd("Test aligning TUM images.", ' ', "1.0");
  TCLAP::ValueArg<string> config_file_arg(
      "c", "config_file", "A Yaml file with levels configurations", false, "",
      "string");
  TCLAP::ValueArg<int> filter_size_arg("f", "filter_size",
                                       "Filter size for bilateral filtering",
                                       false, 20, "int");
  TCLAP::ValueArg<float> filter_sigma_arg(
      "", "filter_sigma", "Filter sigma for bilateral filtering", false, 10.0f,
      "float");
  TCLAP::SwitchArg bilateral_filter_arg("u", "bilateral",
                                        "Use bilateral filter.", false);

  TCLAP::SwitchArg show_images_arg("", "show_images", "Show images.", false);

  TCLAP::UnlabeledValueArg<string> depth_ref(
      "depth_ref", "Reference depth image.", true, "", "string");
  TCLAP::UnlabeledValueArg<string> color_ref(
      "color_ref", "Reference color image.", true, "", "string");

  TCLAP::UnlabeledValueArg<string> depth_curr(
      "depth_curr", "Current depth image.", true, "", "string");
  TCLAP::UnlabeledValueArg<string> color_curr(
      "color_curr", "Current color image.", true, "", "string");

  cmd.add(config_file_arg);
  cmd.add(filter_size_arg);
  cmd.add(filter_sigma_arg);
  cmd.add(show_images_arg);
  cmd.add(bilateral_filter_arg);
  cmd.add(depth_ref);
  cmd.add(color_ref);
  cmd.add(depth_curr);
  cmd.add(color_curr);
  cmd.parse(argc, argv);

  int filter_size = filter_size_arg.getValue();
  float sigma = filter_sigma_arg.getValue();
  bool use_bilateral = bilateral_filter_arg.getValue();

  cv::Mat ref_depth_image =
      cv::imread(depth_ref.getValue(), CV_LOAD_IMAGE_UNCHANGED);
  cv::Mat ref_color_image = cv::imread(color_ref.getValue(), 1);
  cv::Mat curr_depth_image =
      cv::imread(depth_curr.getValue(), CV_LOAD_IMAGE_UNCHANGED);
  cv::Mat curr_color_image = cv::imread(color_curr.getValue(), 1);

  // TUM use factor of 5000 to scale depth images. We use 1000. Here we account
  // for this by scaling accordingly.
  ref_depth_image /= 5;
  curr_depth_image /= 5;

  if (use_bilateral) {
    ref_depth_image = applyBilateralFilter(ref_depth_image, filter_size, sigma);
    curr_depth_image =
        applyBilateralFilter(curr_depth_image, filter_size, sigma);
  }

  PDPProjector::Ptr projector_ptr =
      PDPProjector::makeProjector(Config::Camera::Xtion640x480);

  QApplication app(argc, argv);
  bool show_images = show_images_arg.getValue();
  PDPViewer viewer(projector_ptr, ref_depth_image, curr_depth_image,
                   ref_color_image, curr_color_image, show_images);

  string config_file = config_file_arg.getValue();
  if (!config_file.empty()) {
    YAML::Node config = YAML::LoadFile(config_file);
    for (const auto node : config["levels"]) {
      int scale = node["scale"].as<int>();
      int iterations = node["iterations"].as<int>();
      fprintf(stderr, "adding level: scale = %d, iterations = %d\n", scale,
              iterations);
      viewer.aligner().addLevelParam(
          ProjectiveAligner::LevelParameters(scale, iterations));
    }
  }

  ShowCloudTrigger trigger(&viewer, &viewer.aligner(),
                           BaseAligner::TriggerEvent::Iteration, 1);

  viewer.show();
  app.exec();

  return 0;
}
