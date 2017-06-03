#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <qapplication.h>
#include <qevent.h>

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

#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <queue>
#include <vector>

#include "config/config.h"
#include "srrg_projective_icp/pdp_aligner.h"
#include "srrg_projective_icp/pdp_tracker.h"
#include "srrg_projective_icp/utils.h"
#include "tclap/CmdLine.h"

using namespace std;
using namespace TCLAP;
using namespace srrg_core;

using Cloud=srrg_core::Cloud3D;

using srrg_nicp::ProjectiveAligner;
using srrg_nicp::BaseAligner;

using srrg_nicp_tracker::Tracker;
using srrg_nicp_tracker_gui::TrackerViewer;

using srrg_projective_icp::PDPTracker;
using srrg_projective_icp::PDPAligner;

using TrackerUniquePtr = std::unique_ptr<Tracker>;
using ViewerUniquePtr = std::unique_ptr<TrackerViewer>;
TrackerUniquePtr tracker = nullptr;
QApplication* app = nullptr;

void saveCloud(const std::string& prefix, int& num);
typedef Eigen::Matrix<float, 7, 1> Vector7f;
Vector7f t2v7(const Eigen::Isometry3f& t);
void printFullT(const double& timestamp, const Eigen::Isometry3f& T);
std::ofstream* eval_writer = nullptr;

class ShowIntermediateCloudTrigger : public BaseAligner::Trigger {
 public:
  ShowIntermediateCloudTrigger(TrackerViewer* viewer, BaseAligner* _aligner)
      : BaseAligner::Trigger(_aligner, BaseAligner::Optimization, 0) {
    _viewer = viewer;
  }

  virtual void action(BaseAligner::TriggerEvent, void* parameters = 0) {
    _viewer->updateGL();
    app->processEvents();
    // PDPAligner* pdp_aligner = dynamic_cast<ProjectiveAligner*>(aligner());
    // if(0 && projective_aligner) {
    //   ProjectiveCorrespondenceFinder& finder=projective_aligner->finder();
    //   cv::imshow("reference", finder.referenceZBuffer());
    //   cv::imshow("current", finder.zBuffer());
    //   cv::waitKey();
    // }
    // cerr << "  Aligner Transform: " << t2v(aligner()->T()).transpose() <<
    // endl;
  }
  TrackerViewer* _viewer;
};

struct CloudAndPose {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  CloudAndPose(int index_, Cloud* cloud_, const Eigen::Isometry3f& pose_)
      : index(index_), cloud(cloud_), pose(pose_) {}
  ~CloudAndPose() {
    if (cloud) delete cloud;
  }
  int index;
  Cloud* cloud;
  Eigen::Isometry3f pose;
};

typedef std::list<CloudAndPose*> CloudAndPosePtrList;

class RelocalizerTrigger : public Tracker::Trigger {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  RelocalizerTrigger(PDPTracker* tracker, int event, int priorory)
      : Tracker::Trigger(tracker, event, priorory) {
    cerr << " name: RelocalizerTrigger " << endl;

    aligner = new PDPAligner(tracker->projectorPtr());
    aligner->setIterations(20);
    _translation_threshold = 0.1;
    _rotation_threshold = 0.25;
    _last_anchor_pose.setIdentity();
    count = 0;
  }

  void action(Tracker::TriggerEvent event) {
    float _min_inliers_fraction = 0.5;
    float _min_inliers_ratio = 0.9;
    if (event & Tracker::REFERENCE_FRAME_RESET) {
      cerr << "inserting first frame";
      // for (CloudAndPose* cwp: clouds)
      //    delete cwp;
      // clouds.clear();
      CloudAndPose* cwp = new CloudAndPose(
          count++, new Cloud(_tracker->currentModel()), _tracker->globalT());
      _last_anchor_pose = _tracker->globalT();
      // voxelize(*(cwp->cloud), 0.025);
      clouds.push_back(cwp);
      saveNewCloud(cwp);
      return;
    }
    if (event & Tracker::TRACKING_DONE) {
      Eigen::Isometry3f delta =
          _last_anchor_pose.inverse() * _tracker->globalT();
      Eigen::AngleAxisf delta_alpha(delta.linear());
      if (delta.translation().norm() < _translation_threshold &&
          fabs(delta_alpha.angle()) < _rotation_threshold)
        return;
    }

    cerr << "Relocalization triggered, clouds in pool:" << clouds.size()
         << endl;
    checkForCandidates();
    CloudAndPose* cap = 0;
    Eigen::Isometry3f transform = Eigen::Isometry3f::Identity();
    float best_inlier_ratio = 0;
    if (good_ones.size()) {
      cerr << "checking candidate " << count << endl;
      Cloud current_model(_tracker->currentModel());
      current_model.voxelize(0.025);
      aligner->setReferenceModel(&current_model);
      for (CloudAndPose* cwp : good_ones) {
        aligner->setCurrentModel(cwp->cloud);
        Eigen::Isometry3f initial_guess =
            _tracker->globalT().inverse() * cwp->pose;
        aligner->align(initial_guess);
        aligner->setReferenceUnchangedHint(
            true);  // this stays for the subsequent registrations
        int num_inliers = 0;
        int num_outliers = 0;
        const std::vector<float>& errors = aligner->solver()->errors();
        float max_error = aligner->solver()->maxError();
        for (size_t i = 0; i < errors.size(); ++i) {
          if (errors[i] == -1) continue;
          if (errors[i] < 0)
            num_outliers++;
          else
            num_inliers++;
        }
        cerr << "id: " << cwp->index << " points: " << current_model.size()
             << " inliers: " << num_inliers << " outliers:" << num_outliers
             << endl;
        if (num_inliers < _min_inliers_fraction * current_model.size()) {
          cerr << "fail [too few inliers]";
          continue;
        }
        float inliers_ratio =
            (float)num_inliers / (float)(num_inliers + num_outliers);
        if (inliers_ratio < _min_inliers_ratio) {
          cerr << "fail [too bad inlier/outlier ratio]";
          continue;
        }
        if (inliers_ratio > best_inlier_ratio) {
          cap = cwp;
          transform = aligner->T().inverse();
          best_inlier_ratio = inliers_ratio;
        }
      }
    }
    if (!cap) {
      // get the current position from the tracker, and see
      // if you have a decent pose around;
      cerr << "New local map: " << count << endl;
      CloudAndPose* cwp = new CloudAndPose(
          count++, new Cloud(_tracker->currentModel()), _tracker->globalT());
      // voxelize(*(cwp->cloud), 0.025);
      clouds.push_back(cwp);
      _tracker->setReferenceToCurrent();
      _last_anchor_pose = _tracker->globalT();
      saveNewCloud(cwp);
    } else {
      // Relocalizing in old cloud
      cerr << "Relocalization activated on local map:" << cap->index << endl;
      Cloud new_reference = *cap->cloud;
      new_reference.transformInPlace(transform.inverse());
      _tracker->setReferenceModel(new_reference);
      _last_anchor_pose = cap->pose;
      _tracker->setGlobalT(cap->pose * transform);
    }
  }

  void saveNewCloud(CloudAndPose* cwp) {
    Cloud saved_cloud = *cwp->cloud;
    saved_cloud.voxelize(0.025);
    saved_cloud.transformInPlace(_tracker->globalT());
    char buf[1024];
    sprintf(buf, "anchor-%03d.cloud", count);
    ofstream os(buf);
    saved_cloud.write(os);
  }

  void checkForCandidates() {
    good_ones.clear();
    Eigen::Isometry3f inverse_global_t = _tracker->globalT().inverse();
    for (CloudAndPose* cwp : clouds) {
      const Eigen::Isometry3f& pose = cwp->pose;
      std::cerr << inverse_global_t.matrix() << std::endl;
      std::cerr << pose.matrix() << std::endl;
      Eigen::Isometry3f delta = inverse_global_t * pose;
      Eigen::AngleAxisf delta_angle(delta.linear());
      if (delta.translation().norm() < _translation_threshold &&
          fabs(delta_angle.angle()) < _rotation_threshold) {
        good_ones.push_back(cwp);
      }
    }
    if (good_ones.size()) {
      cerr << "found " << good_ones.size() << " candidates" << endl;
    } else {
      cerr << " nothing found" << endl;
    }
  }
  Eigen::Isometry3f _last_anchor_pose;
  CloudAndPosePtrList good_ones;
  CloudAndPosePtrList clouds;
  PDPAligner* aligner;
  int count;
  float _translation_threshold;
  float _rotation_threshold;
  bool relocalizing;
};

int main(int argc, char** argv) {
  CmdLine cmd(
      "Tracker for txtio input from a kinect camera. "
      "Once the gui has started you can: \n"
      " -dump the current cloud          ( W key)\n"
      " -toggle image dumping for movies ( D key)\n"
      " -pause/start the tracker         ( P key)\n"
      " -reset the cloud                 ( R key)\n",
      ' ', "1.0");
  ValueArg<string> config_file_arg("c", "config_file",
                                   "A Yaml file with levels configurations",
                                   false, "config_320x240.yml", "string");
  ValueArg<string> output_file_arg("o", "output_file",
                                   "Where to write the output model.", false,
                                   "", "string");
  ValueArg<string> eval_file_arg("e", "evaluation_file",
                                 "Where to write the output tracking result.",
                                 false, "", "string");
  MultiArg<string> depth_topic_arg("t", "depth_topic",
                                   "Which image topic to use. Use all if unset",
                                   true, "string");
  MultiArg<string> color_topic_arg("", "rgb_topic",
                                   "Color topic. Number of color topics "
                                   "must match the number of depth "
                                   "topics.",
                                   false, "string");
  ValueArg<float> damping_arg("d", "damping", "Damping for solver", false, 100,
                              "float");
  ValueArg<float> bad_points_ratio_arg("b", "bad_points_ratio",
                                       "Ratio for the number of bad points.",
                                       false, 0.2f, "float");

  SwitchArg bilateral_filter_arg(
      "u", "bilateral", "Use bilateral filter on depth images.", false);
  SwitchArg cam_only_arg(
      "", "cam_only",
      "if set ignores the odometry and operates in the camera frame.", false);
  SwitchArg relocalize_arg(
      "", "relocalize", "if set enables local map clipping and resume.", false);

  UnlabeledValueArg<string> input_file_arg(
      "input_file", "Input file in txtio format", true, "", "string");
  // add params to cmd
  cmd.add(config_file_arg);
  cmd.add(output_file_arg);
  cmd.add(eval_file_arg);
  cmd.add(depth_topic_arg);
  cmd.add(color_topic_arg);
  cmd.add(damping_arg);
  cmd.add(bad_points_ratio_arg);

  cmd.add(bilateral_filter_arg);
  cmd.add(cam_only_arg);
  cmd.add(relocalize_arg);

  cmd.add(input_file_arg);
  cmd.parse(argc, argv);

  std::string config_file = pdp::CONFIG_PATH + config_file_arg.getValue();
  if (!srrg_projective_icp::fileExists(config_file)) {
    string msg = "config file '" + config_file + "' does not exist.";
    throw std::runtime_error(msg);
    return 1;
  }
  fprintf(stderr, "[INFO]: using config: %s\n", config_file.c_str());
  std::string output_filename = "";
  std::vector<std::string> depth_topics = depth_topic_arg.getValue();
  std::vector<std::string> rgb_topics = color_topic_arg.getValue();
  if (depth_topics.size() != rgb_topics.size()) {
    throw std::runtime_error(
        "Number of depth topics and rgb topics is different!");
    return 1;
  }

  std::string filename = input_file_arg.getValue();
  fprintf(stderr, "[INFO]: reading from %s\n", filename.c_str());

  std::string eval_filename = eval_file_arg.getValue();
  bool eval = (eval_filename != "") ? true : false;
  if (eval) {
    eval_writer = new std::ofstream();
    eval_writer->open(eval_filename);
  }

  float bad_points_ratio = bad_points_ratio_arg.getValue();
  float damping = damping_arg.getValue();
  bool cam_only = cam_only_arg.getValue();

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

  cerr << "constructing tracker ... ";
  tracker = PDPTracker::fromConfigFile(config_file);
  tracker->setBadPointsRatio(bad_points_ratio);
  tracker->aligner().solver()->setDamping(damping);

  if (relocalize_arg.getValue()) {
    tracker->enableMerging(false);
    // tracker->enableAnchoring(anchoring);
    Tracker* tracker_copy = tracker.get();
    PDPTracker* pdp_tracker_copy = dynamic_cast<PDPTracker*>(tracker_copy);
    new RelocalizerTrigger(
        pdp_tracker_copy,
        Tracker::TRACKING_DONE | Tracker::REFERENCE_FRAME_RESET, 2);
    // new ReplaceAnchorTrigger(tracker, Tracker::NEW_ANCHOR_TOGGLED, 1);
    // cerr << " anchoring enabled, merging off" << endl;
  }

  app = new QApplication(argc, argv);

  auto viewer = ViewerUniquePtr(new TrackerViewer(tracker.get()));
  viewer->show();

  int cloud_count = 0;

  MessageReader reader;
  reader.open(filename);

  bool running = false;
  bool save_snapshot = false;
  ofstream snap_stream;
  int snap_count = 0;
  MessageWriter writer;
  writer.open("corrected_poses.txt");
  bool show_changes = 0;
  while (reader.good()) {
    if (running) {
      BaseMessage* msg = reader.readMessage();
      if (!msg) { continue; }
      BaseImageMessage* base_img = dynamic_cast<BaseImageMessage*>(msg);
      if (!base_img) { continue; }
      Matrix6f odom_info;
      odom_info.setIdentity();
      if (!base_img->hasOdom()) { odom_info.setZero(); }

      if (cam_only) { base_img->setOffset(Eigen::Isometry3f::Identity()); }
      if (cam_only) { base_img->setOdometry(Eigen::Isometry3f::Identity()); }

      BaseImageMessage *base_depth_img = 0, *base_rgb_img = 0;
      size_t i;
      for (i = 0; i < synchronizers.size(); i++) {
        synchronizers[i].putMessage(base_img);
        if (synchronizers[i].messagesReady()) {
          base_depth_img = dynamic_cast<BaseImageMessage*>(
              synchronizers[i].messages()[0].get());
          if (synchronizers[i].messages().size() > 1) {
            base_rgb_img = dynamic_cast<BaseImageMessage*>(
                synchronizers[i].messages()[1].get());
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
        tracker->processFrame(
            pinhole_depth_img->image(), rgb_image,
            pinhole_depth_img->cameraMatrix(), pinhole_depth_img->depthScale(),
            pinhole_depth_img->seq(), pinhole_depth_img->timestamp(),
            pinhole_depth_img->topic(), pinhole_depth_img->frameId(),
            pinhole_depth_img->offset(), pinhole_depth_img->odometry(),
            odom_info);
      }

      if (eval) printFullT(pinhole_depth_img->timestamp(), tracker->globalT());

      if (tracker->isTrackBroken()) {
        saveCloud(output_filename, cloud_count);
        tracker->clearStatus();
      }
      viewer->updateGL();
      app->processEvents();
      synchronizers[i].reset();

      if (save_snapshot) {
        if (!snap_stream) { snap_stream.open("images.txt"); }
        char snap_filename[100];
        sprintf(snap_filename, "image-%07d.jpg", snap_count);
        snap_stream << snap_filename << endl;
        viewer->saveSnapshot(QString(snap_filename));
        snap_count++;
      }
    } else {
      app->processEvents();
      usleep(20000);
    }
    QKeyEvent* event = viewer->lastKeyEvent();
    if (event) {
      switch (event->key()) {
        case Qt::Key_W: saveCloud(output_filename, cloud_count); break;
        case Qt::Key_R: tracker->clearStatus(); break;
        case Qt::Key_1: viewer->setFollowCamera(!viewer->followCamera()); break;
        case Qt::Key_D:
          save_snapshot = !save_snapshot;
          cerr << "snapshot now is " << save_snapshot << endl;
          break;
        case Qt::Key_P: running = !running; break;
        case Qt::Key_B:
          //reader = MessageReader();
          reader.open(filename);
          tracker->clearStatus();
          break;
        case Qt::Key_M:
          tracker->enableMerging(!tracker->mergingEnabled());
          break;
        case Qt::Key_J:
          show_changes = !show_changes;
          if (show_changes) {
            tracker->setChangesThreshold(0.05);
          } else {
            tracker->setChangesThreshold(0);
          }
        default: break;
      }
      viewer->keyEventProcessed();
    }
  }
  saveCloud(output_filename, cloud_count);
  writer.close();
  if (eval_writer) eval_writer->close();
  app->exec();

  return 0;
}

void saveCloud(const std::string& prefix, int& num) {
  if (!tracker->referenceGood()) { return; }
  if (!prefix.length()) { return; }

  char buf[1024];
  sprintf(buf, "%s-%05d.cloud", prefix.c_str(), num);
  Cloud c = tracker->referenceModel();
  c.transformInPlace(tracker->globalT());
  ofstream os(buf);
  c.write(os);
  cerr << "Saving cloud in file " << buf << endl;
  num++;
}

//! converts from isometry to 7 vector
//!@param t: an isometry
//!@returns a vector (tx, ty, tz, qx, qy, qz) reptesenting the transform.
//!(qx, qy, qz) are the imaginary part of a normalized queternion, with qw>0.
Vector7f t2v7(const Eigen::Isometry3f& t) {
  Vector7f v;
  v.head<3>() = t.translation();
  Eigen::Quaternionf q(t.linear());
  v(3) = q.x();
  v(4) = q.y();
  v(5) = q.z();
  v(6) = q.w();
  return v;
}

void printFullT(const double& timestamp, const Eigen::Isometry3f& T) {
  Vector7f v = t2v7(T);

  if (eval_writer) {
    *eval_writer << std::setprecision(std::numeric_limits<double>::digits10)
                 << timestamp << " ";
    *eval_writer << std::setprecision(std::numeric_limits<float>::digits10)
                 << v(0) << " " << v(1) << " " << v(2) << " " << v(3) << " "
                 << v(4) << " " << v(5) << " " << v(6) << std::endl;
  }
  //  printf("%lf %f %f %f %f %f %f %f %f\n", timestamp, v(0), v(1), v(2), v(3),
  //   v(4), v(5), v(6));
}
