#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <srrg_types/cloud_3d.h>
#include <srrg_system_utils/system_utils.h>
#include <srrg_messages/message_reader.h>
#include <srrg_messages/message_timestamp_synchronizer.h>
#include <srrg_messages/message_writer.h>
#include <srrg_messages/spherical_image_message.h>
#include <iostream>
#include <vector>
#include "srrg_projective_icp/pdp_pyramid_generator.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/pdp_utils.h"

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
  std::string filename = "";
  std::string result_window_name = "total error tot, id, dn";
  std::string pyramid_window_name = "pyramid";
  cv::namedWindow(result_window_name, CV_WINDOW_NORMAL);
  cv::namedWindow(pyramid_window_name, CV_WINDOW_NORMAL);
  bool solver_verbosity = false;

  int c = 1;
  while (c < argc) {
    if (!strcmp(argv[c], "-h")) {
      printBanner(banner);
      return 1;
    } else if (!strcmp(argv[c], "-t")) {
      c++;
      depth_topic = argv[c];
    } else if (!strcmp(argv[c], "-verbose")) {
      solver_verbosity = true;
    } else {
      filename = argv[c];
    }
    c++;
  }


  float min_depth=1.5f;
  float max_depth=20.f;

  /// Pyramid Calculator
  ///
  PDPPyramidGenerator pdp_pyramid_generator;

  std::vector<int> level_iterations;
  Eigen::Isometry3f offset;
  offset.setIdentity();
  
  // forced_offset.linear()=Eigen::AngleAxisf(1,Eigen::Vector3f(1,0,0)).toRotationMatrix();
  
  //  pdp_pyramid_generator.mutableConfig().sensor_offset=forced_offset;

  pdp_pyramid_generator.mutableConfig().camera_type=PDPPyramidLevel::Spherical;
  pdp_pyramid_generator.mutableConfig().min_depth=min_depth;
  pdp_pyramid_generator.mutableConfig().max_depth=max_depth;

  pdp_pyramid_generator.mutableConfig().scales.push_back(std::make_pair(2,2));
  pdp_pyramid_generator.mutableConfig().normals_max_endpoint_distance=1.f;
  pdp_pyramid_generator.mutableConfig().normals_cross_region_range_col=2;
  pdp_pyramid_generator.mutableConfig().normals_cross_region_range_row=2;
  pdp_pyramid_generator.mutableConfig().normals_blur_region_size=1;
  //  pdp_pyramid_generator.mutableConfig().depth_policy =   PDPPyramidGenerator::Config::Ignore;
  // pdp_pyramid_generator.mutableConfig().normals_policy = PDPPyramidGenerator::Config::Ignore;
  
  level_iterations.push_back(4);

  ///
  PDPSolver full_solver;
  full_solver.mutableConfig().damping               = 1.;
  full_solver.mutableConfig().verbose               = solver_verbosity;
  full_solver.mutableConfig().omega_intensity       = 0.;
  full_solver.mutableConfig().omega_depth           = 1.;
  full_solver.mutableConfig().omega_normals          = 1.;
  full_solver.mutableConfig().depth_error_rejection_threshold = 3.f;
  full_solver.mutableConfig().kernel_chi_threshold = .1f;
  bool pyramid_init = false;

  /// Stats
  double start_time = srrg_core::getTime();
  int number_of_frames_current_window = 0;
  const double measurement_interval_seconds = 2.0;

  MessageReader reader;
  reader.open(filename);

  // The transform
  Eigen::Isometry3f odom;
  odom.setIdentity();

  // The Cloud and pyramid
  PDPPyramidLevelVector previous_pyramid;

  // Transfor to be found by the solver
  Vector6f guess_t;
  guess_t << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  Eigen::Isometry3f guess_T = v2t(guess_t);

  int image_id = 0;

  int skip=1;
  int count=0;
  cerr << "init complete" << endl;
  Float3Image  total_error_image;
  Float3Image  total_pyramid_image;
  Eigen::Isometry3f previous_odom=Eigen::Isometry3f::Identity();
  while (reader.good()) {
    
    BaseMessage* msg = reader.readMessage();
    if (!msg) { continue; }
    SphericalImageMessage* spherical_msg = dynamic_cast<SphericalImageMessage*>(msg);
    if (!spherical_msg) {
      delete msg;
      continue;
    }

    Eigen::Isometry3f  odom=spherical_msg->odometry();
    
    RawDepthImage depth_image;
    spherical_msg->image().copyTo(depth_image);
    const int rows = depth_image.rows;
    const int cols = depth_image.cols;
    RGBImage rgb_image_pece;
    rgb_image_pece.create(rows, cols);
    rgb_image_pece = cv::Vec3b(0,0,0);
    
    const Eigen::Vector4f& K_fuck = spherical_msg->cameraMatrix();
    Eigen::Matrix3f K;
    convertCameraMatrix(K, K_fuck, rows, cols);
    
    if (!pyramid_init) {

      // set camera matrix, rows, cols
      pdp_pyramid_generator.mutableConfig().rows=rows;
      pdp_pyramid_generator.mutableConfig().cols=cols;

      pdp_pyramid_generator.mutableConfig().camera_matrix=K;
      pdp_pyramid_generator.mutableConfig().sensor_offset=spherical_msg->offset();

      cerr << "offset: " << endl;
      cerr <<pdp_pyramid_generator.mutableConfig().sensor_offset.matrix() << endl;
      cerr << "Min Max Depths: "
	   << pdp_pyramid_generator.mutableConfig().min_depth << " "
	   << pdp_pyramid_generator.mutableConfig().max_depth << endl;

      pyramid_init = true;
    }


    // compute a test on PDPPyramidGenerator
    pdp_pyramid_generator.setImages(depth_image, rgb_image_pece);
    pdp_pyramid_generator.compute();

    if (!previous_pyramid.size()){
      previous_pyramid=pdp_pyramid_generator.pyramid();
      previous_odom = odom;
      continue;
    }

    const PDPPyramidLevelVector& pyramid_levels=pdp_pyramid_generator.pyramid();

    // reset the Solver transform to identity() (since here we are testing 1
    // vs 1 data)
    full_solver.setT( previous_odom.inverse()*odom);
    previous_odom = odom;
    
    int idx = pyramid_levels.size() - 1;

    bool next_image = false;
    int increment_id = -1;

    // //from lower resolution to higher
    for (; idx >= 0; --idx) {

      if(next_image){
	next_image = false;
	break;
      }
      const PDPPyramidLevel& pyr=pyramid_levels[idx];
      const Cloud& previous_cloud=previous_pyramid[idx].cloud;

      cerr << "showing images" << endl;
      total_pyramid_image = pyr.getTiledChannels();
      
      cv::imshow("pyramid", total_pyramid_image);

      cerr << "camera matrix: " << endl;
      cerr << pyr.camera_matrix << endl;

      cerr << "image_id: " << image_id++ << endl;

      full_solver.setCloud(previous_cloud);
      full_solver.setPyramidLevel(pyr);

      int computed_iteration = 0;
      bool next_scale = false;

      float prev_error = 0.0f;

      Float5Image channel_error_image, id_channel_error_image, dn_channel_error_image;
      // continue computing, depending on the pressed key
      while(! next_image && ! next_scale) {
	std::cerr << "Image_ID: " << image_id
		  << "\tLev_scale: " << pdp_pyramid_generator.mutableConfig().scales[idx].first
		  << " " << pdp_pyramid_generator.mutableConfig().scales[idx].second
		  << "\t iteration: " << computed_iteration++ << std::endl;
	bool same_frame=true;
	bool optimize=false;
	while(same_frame){
	  char key_pressed = (char)cv::waitKey(0);
	  switch(key_pressed) {
	  case 27:
	  case 32:
	    optimize=true;
	    break;
	  case 43: //+ (increase)
	    if(increment_id != -1){
	      guess_t(increment_id) += 0.01;
	      guess_T = v2t(guess_t);
	      cerr << "guess_t: " << guess_t.transpose() << std::endl;
	    } else {
	      cerr << "select a coordinate using keys 1-6, than use +/- to modify it\n";
	    }
	    break;
	  case 45: //- (increase)
	    if(increment_id != -1){
	      guess_t(increment_id) -= 0.01;
	      guess_T = v2t(guess_t);
	      cerr << "guess_t: " << guess_t.transpose() << std::endl;
	    }else{
	      cerr << "select a coordinate using keys 1-6, than use +/- to modify it\n";
	    }
	    break;
	  case 49:
	    increment_id = 0;
	    cerr << "selected guess_t.x()\n";
	    break;
	  case  50:
	    increment_id = 1;
	    cerr << "selected guess_t.y()\n";
	    break;
	  case 51:
	    increment_id = 2;
	    cerr << "selected guess_t.z()\n";
	    break;
	  case 52:
	    increment_id = 3;
	    cerr << "selected guess_t.qx()\n";
	    break;
	  case 53:
	    increment_id = 4;
	    cerr << "selected guess_t.qy()\n";
	    break;
	  case 54:
	    increment_id = 5;
	    cerr << "selected guess_t.qz()\n";
	    break;
	  case 115: //s (scale)
	    next_scale = true;
	    break;
	  case 110: // n (next)
	    cerr << "next image" << endl;
	    next_image = true;
	    break;
	  }

	  if(next_scale || next_image)
	    break;

	  if (optimize) {
	    full_solver.compute();
	    const float min_value = 0.001;

	    std::cerr << "T:     " << guess_t.transpose() << std::endl;
	    const Eigen::Isometry3f& T = guess_T * full_solver.T();
	    std::cerr << "I+D+N: ";
            std::cerr << "chi: " << full_solver.totalChi() << endl;
            std::cerr << "num_inliers: " << full_solver.numInliers() << endl;
	    std::cerr << "chi diff: "
              << fabs(full_solver.totalChi() - prev_error) << endl;
            std::cerr << "iteration: " << computed_iteration++ << std::endl;
            prev_error = full_solver.totalChi();
	    printTransform(t2v(T), min_value);
	    std::cerr << endl;

	    total_error_image=full_solver.getTiledErrorImage();

	    if (! total_error_image.empty())
	      cv::imshow(result_window_name, total_error_image);
	    optimize=false;
	  }
	}
      }
    }
    previous_pyramid=pyramid_levels;

    ++number_of_frames_current_window;

  }
  return 0;
}
