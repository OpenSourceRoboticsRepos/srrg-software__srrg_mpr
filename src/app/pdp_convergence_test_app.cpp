#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <srrg_types/cloud_3d.h>
#include <srrg_system_utils/system_utils.h>
#include <srrg_messages/message_reader.h>
#include <srrg_messages/message_timestamp_synchronizer.h>
#include <srrg_messages/message_writer.h>
#include <srrg_messages/pinhole_image_message.h>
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
  std::string rgb_topic = "";
  std::string filename = "";
  std::string output_filename = "";
  std::string result_window_name = "total error tot, id, dn";
  std::string pyramid_window_name = "pyramid";
  cv::namedWindow(result_window_name, CV_WINDOW_NORMAL);
  cv::namedWindow(pyramid_window_name, CV_WINDOW_NORMAL);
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


  float min_depth=0.3f;
  float max_depth=5.f;

  /// Pyramid Calculator
  ///
  PDPPyramidGenerator pdp_pyramid_generator;

  std::vector<int> level_iterations;
  pdp_pyramid_generator.config().min_depth=min_depth;
  pdp_pyramid_generator.config().max_depth=max_depth;

  pdp_pyramid_generator.config().scales.push_back(2);
  level_iterations.push_back(4);

  pdp_pyramid_generator.config().scales.push_back(4);
  level_iterations.push_back(8);

  pdp_pyramid_generator.config().scales.push_back(8);
  level_iterations.push_back(20);

  ///
  PDPSolver full_solver;
  full_solver.config().damping               = 1.;
  full_solver.config().verbose               = solver_verbosity;
  full_solver.config().omega_intensity       = 1.;
  full_solver.config().omega_depth           = 1.;
  full_solver.config().omega_normals          = 1.;

  PDPSolver id_solver;
  id_solver.config()=full_solver.config();
  id_solver.config().omega_normals          = 0.;

  PDPSolver dn_solver;
  dn_solver.config() = full_solver.config();
  dn_solver.config().omega_intensity       = 0.;

  bool pyramid_init = false;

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

  while (reader.good()) {
    BaseMessage* msg = reader.readMessage();
    if (!msg) { continue; }
    BaseImageMessage* base_img = dynamic_cast<BaseImageMessage*>(msg);
    if (!base_img) {
      delete msg;
      continue;
    }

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

    if (!pyramid_init) {

      // set camera matrix, rows, cols
      const int rows = rgb_image.rows;
      const int cols = rgb_image.cols;
      pdp_pyramid_generator.config().rows=rows;
      pdp_pyramid_generator.config().cols=cols;

      pdp_pyramid_generator.config().camera_matrix=K;

      cerr << "Min Max Depths: "
	   << pdp_pyramid_generator.config().min_depth << " "
	   << pdp_pyramid_generator.config().max_depth << endl;

      pyramid_init = true;
    }


    // compute a test on PDPPyramidGenerator
    pdp_pyramid_generator.setImages(depth_image, rgb_image);
    pdp_pyramid_generator.compute();

    if (!previous_pyramid.size()){
      previous_pyramid=pdp_pyramid_generator.pyramid();
      continue;
    }

    const PDPPyramidLevelVector& pyramid_levels=pdp_pyramid_generator.pyramid();

    // reset the Solver transform to identity() (since here we are testing 1
    // vs 1 data)
    full_solver.setT();
    id_solver.setT();
    dn_solver.setT();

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
      Float3Image full_assembled_dcol;
      // no offset no scaling on intensity
      // no offset, scaling at 0.3 on depth
      // default for normals

      FloatImage full_depth     = pyr.getChannel(PDPPyramidLevel::Depth, PDPPyramidLevel::Plain);
      FloatImage full_intensity = pyr.getChannel(PDPPyramidLevel::Intensity, PDPPyramidLevel::Plain);
      Float3Image full_normals  = pyr.getChannel(PDPPyramidLevel::Normals, PDPPyramidLevel::Plain);
      Float5Image full_folded;
      foldFloat5Image(full_folded, full_intensity, full_depth, full_normals);
      Float3Image full_assembled;
      assembleFloat5Image(full_assembled, full_folded, 0.0, 1., 0.0, 0.3);


      FloatImage full_drow_depth     = pyr.getChannel(PDPPyramidLevel::Depth, PDPPyramidLevel::RowDerivative);
      FloatImage full_drow_intensity = pyr.getChannel(PDPPyramidLevel::Intensity, PDPPyramidLevel::RowDerivative);
      Float3Image full_drow_normals  = pyr.getChannel(PDPPyramidLevel::Normals, PDPPyramidLevel::RowDerivative);
      Float5Image full_drow_folded;
      foldFloat5Image(full_drow_folded, full_drow_intensity, full_drow_depth, full_drow_normals);
      Float3Image full_drow_assembled;
      assembleFloat5Image(full_drow_assembled, full_drow_folded, 0.0, 1., 0.0, 0.3);


      FloatImage full_dcol_depth     = pyr.getChannel(PDPPyramidLevel::Depth, PDPPyramidLevel::ColumnDerivative);
      FloatImage full_dcol_intensity = pyr.getChannel(PDPPyramidLevel::Intensity, PDPPyramidLevel::ColumnDerivative);
      Float3Image full_dcol_normals  = pyr.getChannel(PDPPyramidLevel::Normals, PDPPyramidLevel::ColumnDerivative);
      Float5Image full_dcol_folded;
      foldFloat5Image(full_dcol_folded, full_dcol_intensity, full_dcol_depth, full_dcol_normals);
      Float3Image full_dcol_assembled;
      assembleFloat5Image(full_dcol_assembled, full_dcol_folded, 0.0, 1., 0.0, 0.3);


      stack3Images(total_pyramid_image,
		   full_assembled,
		   full_drow_assembled,
		   full_dcol_assembled);

      cv::imshow("pyramid", total_pyramid_image);

      cerr << "camera matrix: " << endl;
      cerr << pyr.camera_matrix << endl;

      cerr << "image_id: " << image_id++ << endl;

      full_solver.setCloud(previous_cloud);
      full_solver.setPyramidLevel(pyr);

      id_solver.setCloud(previous_cloud);
      id_solver.setPyramidLevel(pyr);

      dn_solver.setCloud(previous_cloud);
      dn_solver.setPyramidLevel(pyr);

      int computed_iteration = 0;
      bool next_scale = false;

      float prev_error = 0.0f;

      Float5Image channel_error_image, id_channel_error_image, dn_channel_error_image;
      // continue computing, depending on the pressed key
      while(! next_image && ! next_scale) {
	std::cerr << "Image_ID: " << image_id
		  << "\tLev_scale: " << pdp_pyramid_generator.config().scales[idx]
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
	    id_solver.compute();
	    dn_solver.compute();
	    const float min_value = 0.001;

	    std::cerr << "T:     " << guess_t.transpose() << std::endl;
	    const Eigen::Isometry3f& T = guess_T * full_solver.T();
	    std::cerr << "I+D+N: ";
            std::cerr << "chi: " << full_solver.totalChi() << endl;
	    std::cerr << "chi diff: "
              << fabs(full_solver.totalChi() - prev_error) << endl;
            std::cerr << "iteration: " << computed_iteration++ << std::endl;
            prev_error = full_solver.totalChi();
	    printTransform(t2v(T), min_value);
	    std::cerr << endl;

	    const Eigen::Isometry3f& T_id = guess_T * id_solver.T();
	    std::cerr << "I+D:   ";
	    std::cerr << "chi: " << id_solver.totalChi() << endl;
	    printTransform(t2v(T_id), min_value);
	    std::cerr << endl;

	    const Eigen::Isometry3f& T_dn = guess_T * dn_solver.T();
	    std::cerr << "chi: " << dn_solver.totalChi() << endl;
	    std::cerr << "D+N:   ";
	    printTransform(t2v(T_dn),min_value);
	    std::cerr << endl;


	    FloatImage full_error_intensity=full_solver.getErrorImage(PDPPyramidLevel::Intensity);
	    FloatImage full_error_depth=full_solver.getErrorImage(PDPPyramidLevel::Depth);
	    Float3Image full_error_normals=full_solver.getErrorImage(PDPPyramidLevel::Normals);
	    Float5Image full_error_folded;
	    foldFloat5Image(full_error_folded, full_error_intensity, full_error_depth, full_error_normals);
	    Float3Image full_error_image;
	    assembleFloat5Image(full_error_image, full_error_folded, 0.5, 1, 0.5, 2.);

	    FloatImage id_error_intensity=id_solver.getErrorImage(PDPPyramidLevel::Intensity);
	    FloatImage id_error_depth=id_solver.getErrorImage(PDPPyramidLevel::Depth);
	    Float3Image id_error_normals=id_solver.getErrorImage(PDPPyramidLevel::Normals);
	    Float5Image id_error_folded;
	    foldFloat5Image(id_error_folded, id_error_intensity, id_error_depth, id_error_normals);
	    Float3Image id_error_image;
	    assembleFloat5Image(id_error_image, id_error_folded, 0.5, 1, 0.5, 2.);

	    FloatImage dn_error_intensity=dn_solver.getErrorImage(PDPPyramidLevel::Intensity);
	    FloatImage dn_error_depth=dn_solver.getErrorImage(PDPPyramidLevel::Depth);
	    Float3Image dn_error_normals=dn_solver.getErrorImage(PDPPyramidLevel::Normals);
	    Float5Image dn_error_folded;
	    foldFloat5Image(dn_error_folded, dn_error_intensity, dn_error_depth, dn_error_normals);
	    Float3Image dn_error_image;
	    assembleFloat5Image(dn_error_image, dn_error_folded, 0.5, 1, 0.5, 2.);


	    stack3Images(total_error_image,
			 full_error_image,
			 id_error_image,
			 dn_error_image);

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
