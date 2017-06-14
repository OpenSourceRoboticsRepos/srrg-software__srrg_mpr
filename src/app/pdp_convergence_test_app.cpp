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

#ifdef SRRG_DVO_COMPARISON

#include <dvo/core/surface_pyramid.h>
#include <dvo/dense_tracking.h>

using namespace dvo;
using namespace dvo::core;

DenseTracker *dvo_tracker = 0;
RgbdCameraPyramid *camera = 0;
RgbdImagePyramidPtr current, reference;

void dvoInitCose(const DenseTracker::Config &dvo_tracker_cfg,
                 const IntrinsicMatrix &intrinsics, const float &width,
                 const float &height) {
  dvo_tracker = new DenseTracker(dvo_tracker_cfg);
  camera = new RgbdCameraPyramid(width, height, intrinsics);
  camera->build(dvo_tracker_cfg.getNumLevels());
  std::cerr << "Tracker Initialized " << std::endl;
}

#endif //SRRG_DVO_COMPARISON


using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;
using srrg_nicp::PinholeProjector;
using srrg_core::PinholeCameraInfo;
using Cloud=srrg_core::Cloud3D;

bool input_image_placed = false;
bool error_image_placed = false;

#define CERR_BAD(x) std::cerr << "\033[22;31;1m" << x << "\033[0m";
#define CERR_GOOD(x) std::cerr << "\033[22;32;1m" << x << "\033[0m";

void printTransform(const Vector6f& t, const float& min) {
  for (int i = 0; i < 6; ++i){
    if(fabs(t(i)) < min) {
      CERR_GOOD(t(i))
	}else{
      CERR_BAD(t(i))
	}
    std::cerr << " ";
  }
  std::cerr << std::endl;

}

void visualizeErrorImage(const Float5Image& error_image, const string& image_name = "ERROR Image") {
  cv::Mat image_dst;
  cv::Mat image3_dst;
  std::vector<cv::Mat> splitted_img;
  cv::split(error_image, splitted_img);
  //cv::imshow("INPUT intensity", splitted_img[0]);
  //cv::imshow("INPUT depth", splitted_img[1]);
  std::vector<cv::Mat> normal_splitted;
  normal_splitted.resize(3);
  normal_splitted[0] = splitted_img[2] + 0.5f;
  normal_splitted[1] = splitted_img[3] + 0.5f;
  normal_splitted[2] = splitted_img[4] + 0.5f;
  cv::Mat normal_image;
  cv::merge(normal_splitted, normal_image);
  cv::hconcat(splitted_img[0] + 0.5f, splitted_img[1] + 0.5f , image_dst); // horizontal

  Float3Image image_dst_replicated_channels;
  std::vector<cv::Mat> image_dst_replicated(3);
  image_dst_replicated[0] = image_dst;
  image_dst_replicated[1] = image_dst;
  image_dst_replicated[2] = image_dst;
  cv::merge(image_dst_replicated, image_dst_replicated_channels);

  cv::hconcat(image_dst_replicated_channels, normal_image, image3_dst);
  cv::imshow(image_name, image3_dst);
}

void visualizeImages(const Float5Image& image,
		     const Float5Image& sobel_row_image,
		     const Float5Image& sobel_col_image,
		     const string& image_name = "INPUT") {
  cv::Mat image_dst;
  cv::Mat image3_dst;
  std::vector<cv::Mat> splitted_img;
  cv::split(image, splitted_img);
  //cv::imshow("INPUT intensity", splitted_img[0]);
  // cv::imshow("INPUT depth", splitted_img[1]);
  std::vector<cv::Mat> normal_splitted;
  normal_splitted.resize(3);
  normal_splitted[0] = splitted_img[2] + 0.5f;
  normal_splitted[1] = splitted_img[3] + 0.5f;
  normal_splitted[2] = splitted_img[4] + 0.5f;
  cv::Mat normal_image;
  cv::merge(normal_splitted, normal_image);
  //cv::imshow("INPUT normals", normal_image);
  cv::hconcat(splitted_img[0], splitted_img[1] / 3.0f, image_dst); // horizontal
  //  cv::imshow("composite", image_dst);

  cv::Mat sobel_row_dst;
  std::vector<cv::Mat> splitted_sobel_row_img;
  cv::split(sobel_row_image, splitted_sobel_row_img);
  //  cv::imshow("INPUT sobel row intensity", splitted_sobel_row_img[0]);
  //cv::imshow("INPUT sobel row depth", splitted_sobel_row_img[1]);
  std::vector<cv::Mat> normal_sobel_row_splitted;
  normal_sobel_row_splitted.resize(3);
  normal_sobel_row_splitted[0] = splitted_sobel_row_img[2] + 0.5f;
  normal_sobel_row_splitted[1] = splitted_sobel_row_img[3] + 0.5f;
  normal_sobel_row_splitted[2] = splitted_sobel_row_img[4] + 0.5f;
  cv::Mat normal_sobel_row_image;
  cv::merge(normal_sobel_row_splitted, normal_sobel_row_image);
  cv::hconcat(splitted_sobel_row_img[0]  + 0.5f, splitted_sobel_row_img[1]  + 0.5f, sobel_row_dst);
  //cv::imshow("INPUT sobel row normals", normal_sobel_row_image);

  cv::Mat sobel_col_dst;
  std::vector<cv::Mat> splitted_sobel_col_img;
  cv::split(sobel_col_image, splitted_sobel_col_img);
  //cv::imshow("INPUT sobel col intensity", splitted_sobel_col_img[0]);
  //cv::imshow("INPUT sobel col depth", splitted_sobel_col_img[1]);
  std::vector<cv::Mat> normal_sobel_col_splitted;
  normal_sobel_col_splitted.resize(3);
  normal_sobel_col_splitted[0] = splitted_sobel_col_img[2] + 0.5f;
  normal_sobel_col_splitted[1] = splitted_sobel_col_img[3] + 0.5f;
  normal_sobel_col_splitted[2] = splitted_sobel_col_img[4] + 0.5f;
  cv::Mat normal_sobel_col_image;
  cv::merge(normal_sobel_col_splitted, normal_sobel_col_image);
  cv::hconcat(splitted_sobel_col_img[0] + 0.5f, splitted_sobel_col_img[1]  + 0.5f, sobel_col_dst);
  //cv::imshow("INPUT sobel col normals", normal_sobel_col_image);

  cv::vconcat(image_dst, sobel_row_dst, image_dst);
  cv::vconcat(image_dst, sobel_col_dst, image_dst);
  //  cv::imshow("INPUT",image_dst);

  Float3Image image_dst_replicated_channels;
  std::vector<cv::Mat> image_dst_replicated(3);
  image_dst_replicated[0] = image_dst;
  image_dst_replicated[1] = image_dst;
  image_dst_replicated[2] = image_dst;
  cv::merge(image_dst_replicated, image_dst_replicated_channels);

  cv::vconcat(normal_image, normal_sobel_row_image, image3_dst);
  cv::vconcat(image3_dst, normal_sobel_col_image, image3_dst);

  cv::hconcat(image_dst_replicated_channels, image3_dst, image3_dst);
  cv::imshow(image_name, image3_dst);
  if(!input_image_placed) {
    cv::moveWindow(image_name, 0, 0);
    input_image_placed = true;
  }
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


#ifdef SRRG_DVO_COMPARISON
  cerr << "DVO comparison ENABLED" << std::endl;
  IntrinsicMatrix intrinsics;
  DenseTracker::Config dvo_tracker_cfg;
  Eigen::Affine3d accumulated_transform(Eigen::Affine3d::Identity());
  Eigen::Affine3d latest_absolute_transform_;
  latest_absolute_transform_.setIdentity();
  Eigen::Affine3d from_baselink_to_asus;
  from_baselink_to_asus.setIdentity();
#endif //SRRG_DVO_COMPARISON


  /// Projector
  ///
  PinholeCameraInfo* camera_info = new PinholeCameraInfo();
  PinholeProjector* projector = new PinholeProjector();

  /// Pyramid Calculator
  ///
  PyramidCalculator pyramid_calculator;
  pyramid_calculator.setDebug(false);

   pyramid_calculator.addLevelParameter(2, 20);
  //pyramid_calculator.addLevelParameter(4, 50);
  //  pyramid_calculator.addLevelParameter(8, 50);

  const LevelParametersVector& level_parameter_vector =
      pyramid_calculator.levelParametersVector();

  /// Cloud Sparsifier
  ///
  CloudSparsifier cloud_sparsifier;
  cloud_sparsifier.setLevelParametersVector(level_parameter_vector);

  /// Minimal Solver
  const float max_distance = 3.f;
  ///
  MinimalSolver full_solver;
  full_solver.setMinMaxDepth(projector->minDistance(), max_distance);
  full_solver.setDamping(1);
  full_solver.setVerbosity(solver_verbosity);
  full_solver.setChannelErrorGeneration();
  full_solver.setOmegas(1.f, 1.f, 10.f);

  MinimalSolver id_solver;
  id_solver.setMinMaxDepth(projector->minDistance(), max_distance);
  id_solver.setDamping(1);
  id_solver.setVerbosity(solver_verbosity);
  id_solver.setChannelErrorGeneration();
  id_solver.setOmegas(1.f, 1.f, 0.f);

  MinimalSolver dn_solver;
  dn_solver.setMinMaxDepth(projector->minDistance(), max_distance);
  dn_solver.setDamping(1);
  dn_solver.setVerbosity(solver_verbosity);
  dn_solver.setChannelErrorGeneration();
  dn_solver.setOmegas(0.f, 1.f, 1.f);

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

  // Transfor to be found by the solver
  Vector6f guess_t;
  guess_t << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  Eigen::Isometry3f guess_T = v2t(guess_t);

  int image_id = 0;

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


#ifdef SRRG_DVO_COMPARISON
	float fx = K(0, 0);
	float fy = K(1, 1);
	float cx = K(0, 2);
	float cy = K(1, 2);
	intrinsics = IntrinsicMatrix::create(fx, fy, cx, cy);
	dvo_tracker_cfg = DenseTracker::getDefaultConfig();
	dvoInitCose(dvo_tracker_cfg, intrinsics, cols, rows);
#endif //SRRG_DVO_COMPARISON

      }

#ifdef SRRG_DVO_COMPARISON
    // here we can get the rgb and depth images
    cv::Mat rgb_in = base_rgb_img->image();
    cv::Mat depth_in = pinhole_depth_img->image();
    cv::Mat intensity, depth;
    if (rgb_in.channels() == 3) {
      cv::Mat tmp;
      cv::cvtColor(rgb_in, tmp, CV_BGR2GRAY, 1);
      tmp.convertTo(intensity, CV_32F);
    } else if (rgb_in.channels() == 4) {
      cv::Mat tmp;
      cv::cvtColor(rgb_in, tmp, CV_BGRA2GRAY, 1);
      tmp.convertTo(intensity, CV_32F);
    } else {
      rgb_in.convertTo(intensity, CV_32F);
    }
    if (depth_in.type() == CV_16UC1) {
      SurfacePyramid::convertRawDepthImageSse(depth_in, depth, 0.001);
    } else {
      depth = depth_in;
    }

    current = camera->create(intensity, depth);
    reference = camera->create(intensity, depth);

    Eigen::Isometry3d guess_T_d = guess_T.cast<double> ();
    Eigen::Affine3d transform(guess_T_d);
    std::cerr <<"DVO input: " <<  transform.matrix() << std::endl;
    bool success = dvo_tracker->match(*reference, *current, transform);
    Eigen::Affine3f f_transform = transform.cast<float> ();
    Eigen::Isometry3f dvo_transform;
    dvo_transform.translation() = f_transform.translation();
    dvo_transform.linear() = f_transform.rotation();

#endif // SRRG_DVO_COMPARISON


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
      const UnsignedCharImageVector& masks_vector =
	pyramid_calculator.maskVector();
      const IntImageVector& masks_integral_vector =
	pyramid_calculator.maskIntegralVector();
      
      //replicate the gray image computed with cvtColor in
      // every channel of the RGBImage
      // bad programming, but effective
      cv::Mat gray_image;
      cv::cvtColor(rgb_image, gray_image, CV_RGB2GRAY);
      std::vector<cv::Mat> gray_array(3);
      gray_array[0] = gray_array[1] = gray_array[2] = gray_image;
      RGBImage gray_image_fuck;
      cv::merge(gray_array, gray_image_fuck);


      projector->unproject(cloud, depth_image, gray_image_fuck);
      cloud.transformInPlace(guess_T);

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
      full_solver.resetT();
      id_solver.resetT();
      dn_solver.resetT();

      int idx = k_vec.size() - 1;

      bool next_image = false;
      int increment_id = -1;

      // //from lower resolution to higher
      for (; idx >= 0; --idx) {

	if(next_image){
	  next_image = false;
	  break;
	}

	visualizeImages(full_image_vector[idx], full_image_derivative_row_vector[idx], full_image_derivative_col_vector[idx]);

	image_id++;

	full_solver.setCameraMatrix(k_vec[idx]);
        full_solver.setFullImage(full_image_vector[idx]);
        full_solver.setDerivativeRows(full_image_derivative_row_vector[idx]);
        full_solver.setDerivativeCols(full_image_derivative_col_vector[idx]);
        full_solver.setCloud(*clouds_ptr_vector[idx]);
	full_solver.setMaskImages(masks_vector[idx], masks_integral_vector[idx]);

	id_solver.setCameraMatrix(k_vec[idx]);
        id_solver.setFullImage(full_image_vector[idx]);
        id_solver.setDerivativeRows(full_image_derivative_row_vector[idx]);
        id_solver.setDerivativeCols(full_image_derivative_col_vector[idx]);
        id_solver.setCloud(*clouds_ptr_vector[idx]);

	dn_solver.setCameraMatrix(k_vec[idx]);
        dn_solver.setFullImage(full_image_vector[idx]);
        dn_solver.setDerivativeRows(full_image_derivative_row_vector[idx]);
        dn_solver.setDerivativeCols(full_image_derivative_col_vector[idx]);
        dn_solver.setCloud(*clouds_ptr_vector[idx]);


	int computed_iteration = 0;
	bool next_scale = false;
	Float5Image channel_error_image, id_channel_error_image, dn_channel_error_image;
        // continue computing, depending on the pressed key
        while(true) {
	  std::cerr << "Image_ID: " << image_id
		    << "\tLev_scale: " << level_parameter_vector[idx].scale
		    << "\t iteration: " << computed_iteration++ << std::endl;

	  while(true){
	    char key_pressed = (char)cv::waitKey(100);
	    if(key_pressed == 27 || key_pressed == 32) { //ESC or SPACE
	      break;
	    }
	    if(key_pressed == 43) { //+ (increase)
	      if(increment_id != -1){
		guess_t(increment_id) += 0.01;
		guess_T = v2t(guess_t);
		cerr << "guess_t: " << guess_t.transpose() << std::endl;
	      }else{
		cerr << "select a coordinate using keys 1-6, than use +/- to modify it\n";
	      }
            }
	    if(key_pressed == 45) { //- (decrease)
	      if(increment_id != -1){
		guess_t(increment_id) -= 0.01;
		guess_T = v2t(guess_t);
		cerr << "guess_t: " << guess_t.transpose() << std::endl;
	      }else{
		cerr << "select a coordinate using keys 1-6, than use +/- to modify it\n";
	      }
	    }
	    if(key_pressed == 49) { //1 (mod x)
	      increment_id = 0;
              cerr << "selected guess_t.x()\n";
	    }
	    if(key_pressed == 50) { //2 (mod y)
	      increment_id = 1;
              cerr << "selected guess_t.y()\n";
	    }
	    if(key_pressed == 51) { //3 (mod z)
	      increment_id = 2;
              cerr << "selected guess_t.z()\n";
	    }
	    if(key_pressed == 52) { //4 (mod qx)
	      increment_id = 3;
              cerr << "selected guess_t.qx()\n";
	    }
	    if(key_pressed == 53) { //5 (mod qy)
	      increment_id = 4;
              cerr << "selected guess_t.qy()\n";
	    }
	    if(key_pressed == 54) { //6 (mod qz)
	      increment_id = 5;
              cerr << "selected guess_t.qz()\n";
	    }
	    if(key_pressed == 115) { //s (scale)
	      next_scale = true;
	      break;
	    }
	    if(key_pressed == 110) { // n (next)
	      next_image = true;
	      break;
	    }

	  }

	  if(next_scale || next_image)
	    break;


          full_solver.compute();
	  id_solver.compute();
	  dn_solver.compute();
	  std::cerr << "T:     " << guess_t.transpose() << std::endl;
          const Eigen::Isometry3f& T = guess_T * full_solver.T();
          std::cerr << "I+D+N: ";
	  const float min_value = 0.001;
	  printTransform(t2v(T), min_value);
          const Eigen::Isometry3f& T_id = guess_T * id_solver.T();
          std::cerr << "I+D:   ";
	  printTransform(t2v(T_id), min_value);
          const Eigen::Isometry3f& T_dn = guess_T * dn_solver.T();
          std::cerr << "D+N:   ";
	  printTransform(t2v(T_dn),min_value);
#ifdef SRRG_DVO_COMPARISON
          std::cerr << "DVO:   ";
	  printTransform(t2v(dvo_transform),min_value);
#endif //SRRG_DVO_COMPARISON

	  channel_error_image = full_solver.channelErrorImage();
	  visualizeErrorImage(channel_error_image, "I+D+N Errors");
	  id_channel_error_image = id_solver.channelErrorImage();
	  visualizeErrorImage(id_channel_error_image, "I+D Errors");
	  dn_channel_error_image = dn_solver.channelErrorImage();
	  visualizeErrorImage(dn_channel_error_image, "D+N Errors");

	  if(!error_image_placed) {
	    //this sucks...but
	    cv::moveWindow("I+D+N Errors", 1000, 0);
	    cv::moveWindow("I+D Errors", 1000, 400);
	    cv::moveWindow("D+N Errors", 1000, 800);
	    error_image_placed = true;
	  }

	}
      }


      ++number_of_frames_current_window;
    }

  }

  return 0;
}
