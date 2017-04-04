#include <yaml-cpp/yaml.h>

#include "srrg_projective_icp/pdp_aligner.h"
#include "srrg_projective_icp/pdp_projector.h"
#include "srrg_projective_icp/pdp_tracker.h"

namespace srrg_projective_icp {

using std::string;
using std::unique_ptr;
using srrg_nicp::ProjectiveAligner;
using srrg_nicp_tracker::Tracker;
using srrg_projective_icp::Config;

PDPTracker::PDPTracker(PDPAligner::Ptr aligner_ptr,
                       PDPProjector::Ptr projector_ptr)
    : srrg_nicp_tracker::Tracker(aligner_ptr.get(), projector_ptr.get()),
      _aligner_ptr(aligner_ptr),
      _projector_ptr(projector_ptr) {}

PDPTracker::UniquePtr PDPTracker::makeTracker(Config::Camera config) {
  PDPProjector::Ptr projector_ptr = PDPProjector::makeProjector(config);
  auto aligner_ptr = PDPAligner::Ptr(new PDPAligner(projector_ptr));
  aligner_ptr->addLevelParam(ProjectiveAligner::LevelParameters(16, 20));
  aligner_ptr->addLevelParam(ProjectiveAligner::LevelParameters(8, 20));
  aligner_ptr->addLevelParam(ProjectiveAligner::LevelParameters(4, 20));
  aligner_ptr->addLevelParam(ProjectiveAligner::LevelParameters(2, 20));
  return PDPTracker::UniquePtr(new PDPTracker(aligner_ptr, projector_ptr));
}

PDPTracker::UniquePtr PDPTracker::makeTracker(const string& str_config) {
  return PDPTracker::makeTracker(Config::FromString(str_config));
}

PDPTracker::UniquePtr PDPTracker::fromConfigFile(
    const std::string& config_file) {
  if (config_file.empty()) {
    string msg = "config file '" + config_file + "' is invalid.";
    throw std::runtime_error(msg);
    return nullptr;
  }
  YAML::Node config = YAML::LoadFile(config_file);
  string camera_str = config["camera"].as<string>();
  float threshold = config["threshold"].as<float>();

  // initialize projector and aligner
  PDPProjector::Ptr projector_ptr =
      PDPProjector::makeProjector(Config::FromString(camera_str));
  auto aligner_ptr = PDPAligner::Ptr(new PDPAligner(projector_ptr));

  for (const auto node : config["levels"]) {
    int scale = node["scale"].as<int>();
    int iterations = node["iterations"].as<int>();
    fprintf(stderr, "[INFO]: adding level: scale = %d, iterations = %d\n",
            scale, iterations);
    aligner_ptr->addLevelParam(
        ProjectiveAligner::LevelParameters(scale, iterations));
  }

  fprintf(stderr, "[INFO]: setting delta error threshold: %f\n", threshold);
  aligner_ptr->setThreshold(threshold);
  return PDPTracker::UniquePtr(new PDPTracker(aligner_ptr, projector_ptr));
}

}  // namespace srrg_projective_icp
