#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <srrg_nicp/base_aligner.h>
#include <srrg_nicp/pinhole_projector.h>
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
typedef  std::vector<Cloud, Eigen::aligned_allocator<Cloud> > CloudVector;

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



void assembleErrorImage(Float3Image& image3_dst, const Float5Image& error_image) {
  int rows=error_image.rows;
  int cols=error_image.cols;
  cv::Mat intensity_depth=image3_dst(cv::Rect(0,0,cols*2,rows));
  cv::Mat normals=image3_dst(cv::Rect(2*cols, 0, cols, rows));

  cv::Mat image_dst;
  std::vector<cv::Mat> splitted_img;
  cv::split(error_image, splitted_img);
  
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

  image_dst_replicated_channels.copyTo(intensity_depth);
  normal_image.copyTo(normals);
}

void assemblePyramidImages(Float3Image& image3_dst,
			   const Float5Image& image,
			   const Float5Image& sobel_row_image,
			   const Float5Image& sobel_col_image,
			   const string& image_name = "INPUT") {
  cv::Mat image_dst;
  std::vector<cv::Mat> splitted_img;
  cv::split(image, splitted_img);
  //cv::imshow("INPUT intensity", splitted_img[0]);
  // cv::imshow("INPUT depth", splitted_img[1]);
  std::vector<cv::Mat> normal_splitted;
  normal_splitted.resize(3);
  normal_splitted[0] = splitted_img[2] + .5f;
  normal_splitted[1] = splitted_img[3] + .5f;
  normal_splitted[2] = splitted_img[4] + .5f;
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
  for (size_t i = 0; i < depth_topics.size(); i++) {
    std::vector<string> depth_plus_rgb_topic;
    depth_plus_rgb_topic.push_back(depth_topics[i]);
    depth_plus_rgb_topic.push_back(rgb_topics[i]);
    synchronizers[i].setTopics(depth_plus_rgb_topic);
    synchronizers[i].setTimeInterval(0.03);
  }


  /// Projector
  ///
  PinholeCameraInfo* camera_info = new PinholeCameraInfo();
  PinholeProjector* projector = new PinholeProjector();
  
  /// Pyramid Calculator
  ///
  PyramidCalculator pyramid_calculator;
  pyramid_calculator.setDebug(false);

  //pyramid_calculator.addLevelParameter(1, 2);
  pyramid_calculator.addLevelParameter(2, 4);
  pyramid_calculator.addLevelParameter(4, 8);
  pyramid_calculator.addLevelParameter(8, 20);

  const LevelParametersVector& level_parameter_vector =
    pyramid_calculator.levelParametersVector();

  /// Cloud Sparsifier
  ///
  CloudSparsifier cloud_sparsifier;
  cloud_sparsifier.setLevelParametersVector(level_parameter_vector);

  /// Minimal Solver
  const float max_distance = 5.f;
  ///
  MinimalSolver full_solver;
  full_solver.setMinMaxDepth(projector->minDistance(), max_distance);
  full_solver.setDamping(1);
  full_solver.setVerbosity(solver_verbosity);
  full_solver.setChannelErrorGeneration();
  full_solver.setOmegas(1.f, 1.f, 1.f);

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
  Cloud cloud, previous_cloud;
  
  // Transfor to be found by the solver
  Vector6f guess_t;
  guess_t << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  Eigen::Isometry3f guess_T = v2t(guess_t);

  int image_id = 0;

  int skip=5;
  int count=0;
  cerr << "init complete" << endl;
  Float3Image  total_error_image;
  Float3Image  total_pyramid_image;

  std::vector<Cloud, Eigen::aligned_allocator<Cloud> > cloud_vector;
  
  while (reader.good()) {
    BaseMessage* msg = reader.readMessage();
    if (!msg) { continue; }
    BaseImageMessage* base_img = dynamic_cast<BaseImageMessage*>(msg);
    if (!base_img) { continue; }

    synchronizers[0].putMessage(base_img);
    if (! synchronizers[0].messagesReady()) {
      continue;
    }
    cerr << "messages ready" << endl; 
    count++;
    if (count<skip){
      synchronizers[0].reset();
      continue;
    }
    count=0;
     
    PinholeImageMessage *depth_msg = 0, *rgb_msg = 0;
    depth_msg =
      dynamic_cast<PinholeImageMessage*>(synchronizers[0].messages()[0].get());
    rgb_msg =
      dynamic_cast<PinholeImageMessage*>(synchronizers[0].messages()[1].get());
    
    if (!depth_msg || ! rgb_msg) { continue; }

    RGBImage rgb_image;
    RawDepthImage depth_image;
    rgb_msg->image().copyTo(rgb_image);
    depth_msg->image().copyTo(depth_image);
    const Eigen::Matrix3f K = depth_msg->cameraMatrix();
    synchronizers[0].reset();

    if (!pyramid_and_sparsifier_init) {
      // set camera matrix, rows, cols
      const int rows = rgb_image.rows;
      const int cols = rgb_image.cols;
      // setup pyramid_calculator
      pyramid_calculator.setCameraMatrix(K);
      pyramid_calculator.setRowsCols(rows, cols);
      // setup cloud_sparsifier
      //cloud_sparsifier.setCameraMatrix(K);
      //cloud_sparsifier.setRowsCols(rows, cols);
      // setup projector
      camera_info->setCameraMatrix(K);
      projector->setCameraInfo(camera_info);

      pyramid_and_sparsifier_init = true;

    }


    // compute a test on PyramidCalculator
    pyramid_calculator.setImages(depth_image, rgb_image);
    pyramid_calculator.compute();

      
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
      
    if (!previous_cloud.size())
      cloud_sparsifier.setCloud(cloud);
    else
      cloud_sparsifier.setCloud(previous_cloud);
    previous_cloud=cloud;
      
    cloud_sparsifier.compute();
      
    cerr << "cloud.size: " << cloud.size() << endl;
    // get data
    const CloudsVector& clouds_ptr_vector = cloud_sparsifier.cloudsVector();
    const PyramidLevelVector& pyramid_levels=pyramid_calculator.pyramidLevels();

    if (pyramid_levels.size() != clouds_ptr_vector.size())
      throw std::runtime_error(
			       "size mismatch between Float5ImageVectors AND/OR CloudsVector");

    // reset the Solver transform to identity() (since here we are testing 1
    // vs 1 data)
    full_solver.resetT();
    id_solver.resetT();
    dn_solver.resetT();

    int idx = pyramid_levels.size() - 1;

    bool next_image = false;
    int increment_id = -1;

    // //from lower resolution to higher
    for (; idx >= 0; --idx) {

      if(next_image){
	next_image = false;
	break;
      }
      const PyramidLevel& pyr=pyramid_levels[idx];

      cerr << "showing images" << endl;
      assemblePyramidImages(total_pyramid_image,
			    pyr.full, pyr.full_derivative_r, pyr.full_derivative_c);

      cv::imshow("pyramid", total_pyramid_image);
      cerr << "camera matrix: " << endl;
      cerr << pyr.camera_matrix << endl;
	
      image_id++;

      full_solver.setCameraMatrix(pyr.camera_matrix);
      full_solver.setFullImage(pyr.full);
      full_solver.setDerivativeRows(pyr.full_derivative_r);
      full_solver.setDerivativeCols(pyr.full_derivative_c);
      full_solver.setCloud(*clouds_ptr_vector[idx]);
      full_solver.setMask(pyr.mask);

      id_solver.setCameraMatrix(pyr.camera_matrix);
      id_solver.setFullImage(pyr.full);
      id_solver.setDerivativeRows(pyr.full_derivative_r);
      id_solver.setDerivativeCols(pyr.full_derivative_c);
      id_solver.setCloud(*clouds_ptr_vector[idx]);
      id_solver.setMask(pyr.mask);

      dn_solver.setCameraMatrix(pyr.camera_matrix);
      dn_solver.setFullImage(pyr.full);
      dn_solver.setDerivativeRows(pyr.full_derivative_r);
      dn_solver.setDerivativeCols(pyr.full_derivative_c);
      dn_solver.setCloud(*clouds_ptr_vector[idx]);
      dn_solver.setMask(pyr.mask);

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
	const float min_value = 0.001;

	std::cerr << "T:     " << guess_t.transpose() << std::endl;
	const Eigen::Isometry3f& T = guess_T * full_solver.T();
	std::cerr << "I+D+N: ";
	std::cerr << "error: " << full_solver.totalError() << endl;
	printTransform(t2v(T), min_value);
	std::cerr << endl;
	  
	const Eigen::Isometry3f& T_id = guess_T * id_solver.T();
	std::cerr << "I+D:   ";
	std::cerr << "error: " << id_solver.totalError() << endl;
	printTransform(t2v(T_id), min_value);
	std::cerr << endl;

	const Eigen::Isometry3f& T_dn = guess_T * dn_solver.T();
	std::cerr << "error: " << dn_solver.totalError() << endl;
	std::cerr << "D+N:   ";
	printTransform(t2v(T_dn),min_value);
	std::cerr << endl;


	int rows=full_solver.rows();
	int cols=full_solver.cols();
	total_error_image.create(rows*3, cols*3);
	Float3Image full_error_image=total_error_image(cv::Rect(0,0,cols*3,rows));
	cerr << "full_error, rows: " << full_error_image.rows << " " << full_error_image.cols << endl;	  assembleErrorImage(full_error_image, full_solver.channelErrorImage()); 
	Float3Image id_error_image=total_error_image(cv::Rect(0, rows,  cols*3, rows));
	assembleErrorImage(id_error_image, id_solver.channelErrorImage()); 
	Float3Image dn_error_image=total_error_image(cv::Rect(0, rows*2,  cols*3, rows));
	assembleErrorImage(dn_error_image, dn_solver.channelErrorImage()); 

	if (! total_error_image.empty())
	  cv::imshow("total error tot, id, dn", total_error_image);

      }
    }
      

    ++number_of_frames_current_window;
  }
    

  return 0;
}
