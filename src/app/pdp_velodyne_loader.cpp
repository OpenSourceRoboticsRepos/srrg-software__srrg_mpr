#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <srrg_types/cloud_3d.h>
#include <srrg_system_utils/system_utils.h>
#include <srrg_messages/message_writer.h>
#include <srrg_messages/spherical_image_message.h>

#include <iostream>
#include <fstream>
#include <vector>
#include "srrg_projective_icp/pdp_pyramid_generator.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/pdp_utils.h"

#include <dirent.h> //to folder navigation
#include <math.h>
#include <sstream>
#include <iomanip>

using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;

// From VELODYNE64 specifications
const float VELODYNE_HFOV = 360.0*M_PI/180.0;
const float VELODYNE_VFOV = 26.9*M_PI/180.0;
const float POSITIVE_RAYS = 2.0*M_PI/180.0;

void keyHelp();

bool sortByName(const std::string& file1, const std::string& file2) {
  return file1 < file2;
}

std::vector<std::string> listDirectoryFiles(const std::string& folder_path) {

  std::vector<std::string> file_list; 
  DIR *dir;
  struct dirent *ent;
  if ((dir = opendir (folder_path.c_str())) != NULL) {
    /* print all the files and directories within directory */
    while ((ent = readdir (dir)) != NULL) {
      if(!strcmp(ent->d_name, ".") || !strcmp(ent->d_name, ".."))
	continue;
      //printf ("%s\n", ent->d_name);
      file_list.push_back(ent->d_name);
      
    }
    closedir (dir);
  } else {
    /* could not open directory */
    std::runtime_error("unable to list files in the selected directory");
  }
  sort(file_list.begin(), file_list.end(), sortByName);
  return file_list;
}

//! from here: https://github.com/yanii/kitti-pcl/blob/master/KITTI_README.TXT
void readVelodyneBin(Cloud3D& velodyne_cloud, const std::string& binary_file) {

  velodyne_cloud.clear();

  // load point cloud
  FILE *stream;
  stream = fopen(binary_file.c_str(),"rb");
  if(!stream)
    cerr << "problem in opening file!\n";
  
  // allocate 4 MB buffer (only ~130*4*4 KB are needed)
  int32_t num = 1000000;
  float *data = (float*)malloc(num*sizeof(float));

  // pointers
  float *px = data+0;
  float *py = data+1;
  float *pz = data+2;
  float *pr = data+3;
 
  num = fread(data,sizeof(float),num,stream)/4;
  
  for (int32_t i=0; i<num; i++) {
    RichPoint3D point(Eigen::Vector3f(*px, *py, *pz));
    velodyne_cloud.push_back(point);
    px+=4; py+=4; pz+=4; pr+=4;
  }
  
  fclose(stream);
  free(data);

  
}

struct VelodyneParams{
  int rows;
  int cols;
  float min_depth;
  float max_depth;
  float hres;
  float vres;
  float normals_max_endpoint_distance;
  int normals_cross_region_range_col;
  int normals_cross_region_range_row;
  int normals_blur_region_size;
  void printParams(){
    printf("IMG image_dim: [%d x %d]   depth_range: [%f - %f]   res h-v: [%f - %f]\nPYR normal_max_endpt_dist: [%f]  normal_cross_reg_range_col: [%d] normal_cross_reg_range_row: [%d]  normal_blur_reg_size: [%d]\n",rows,cols,min_depth,max_depth,hres,vres,normals_max_endpoint_distance, normals_cross_region_range_col, normals_cross_region_range_row, normals_blur_region_size);
  }
};


void projectVelodyneCloud(FloatImage& depth_image,
			  const VelodyneParams& velodyne_params,
			  const Cloud3D& velodyne_cloud) {
  const int& rows = velodyne_params.rows;
  const int& cols = velodyne_params.cols;
  const float& min_depth = velodyne_params.min_depth;
  const float& max_depth = velodyne_params.max_depth;
  const float& hres = velodyne_params.hres;
  const float& vres = velodyne_params.vres;
  
  Eigen::Matrix3f camera_matrix;
  convertCameraMatrix(camera_matrix,Eigen::Vector4f(0.f,0.f,-hres,-vres),POSITIVE_RAYS*vres,cols);
  Eigen::Vector3f camera_point = Eigen::Vector3f::Zero();
  Eigen::Vector2f image_point = Eigen::Vector2f::Zero();
  
  depth_image.create(rows, cols);
  depth_image = 0;

  for(size_t i=0; i < velodyne_cloud.size(); ++i) {
    const RichPoint3D& full_point = velodyne_cloud[i];
    float depth = full_point.point().norm();
    if(depth < min_depth || depth > max_depth)
      continue;

    camera_point.x() = atan2(full_point.point().y(), full_point.point().x());
    camera_point.y() = atan2(full_point.point().z(), full_point.point().head<2>().norm());
    camera_point.z() = depth;

    image_point.x()= camera_matrix(0,0)*camera_point.x() + camera_matrix(0,2);
    image_point.y()= camera_matrix(1,1)*camera_point.y() + camera_matrix(1,2);
    
    //int irow = -cvRound(image_point.y()) + rows/2;
    //int icol = -cvRound(image_point.x()) + cols;
    
    int irow = cvRound(image_point.y());
    int icol = cvRound(image_point.x());
    if(irow < 0 || irow > rows || icol < 0 || icol > cols) {
      continue;
    }

    depth_image.at<float>(irow, icol) = depth; 
  }

}

const char* banner[] = {
  "\n\nUsage:   rosrun srrg_projective_icp pdp_velodyne_loader <directory-with-bin>"
  "\n",
  "Example:   ", "Options:\n", "------------------------------------------\n",
  "-o <string>                 dataset output name, default 'out.txt'\n",
  "-h                          this help\n",
  0};


int main(int argc, char** argv) {

  std::string folder_path = "";
  std::string dataset_filename = "out.txt";
  
  int c=1;
  while(c < argc) {
    if(!strcmp(argv[c],"-h")) {
      printBanner(banner);
      return 1;
    } else if(!strcmp(argv[c],"-o")) {
      c++;
      dataset_filename = argv[c];
    }else {
      folder_path = argv[c];
    }
    c++;
  }
  
  cerr << "folder:   " << folder_path << endl;

  // file_list sorted by filename
  std::vector<std::string> file_list = listDirectoryFiles(folder_path);
  // current image index
  const int cloud_number = file_list.size();
  int cloud_id = 0;
  
  bool go_on = true;
  bool load = true;
  bool project = true;
  bool store = false;
  bool generate = false;
  bool pyramid = true;
  
  FloatImage depth_image;
  Float3Image total_pyramid_image;
  VelodyneParams velodyne_params;
  velodyne_params.rows = 64;
  velodyne_params.cols = 870;
  velodyne_params.min_depth = 1.5;
  velodyne_params.max_depth = 120; //VELODYNE_64
  velodyne_params.hres = velodyne_params.cols/VELODYNE_HFOV;
  velodyne_params.vres = velodyne_params.rows/VELODYNE_VFOV;
  velodyne_params.normals_max_endpoint_distance = 1.f;
  velodyne_params.normals_cross_region_range_col = 2;
  velodyne_params.normals_cross_region_range_row = 2;
  velodyne_params.normals_blur_region_size = 2;

  PDPPyramidGenerator pdp_pyramid_generator;
  pdp_pyramid_generator.mutableConfig().camera_type=PDPPyramidLevel::Spherical;
  pdp_pyramid_generator.mutableConfig().scales.push_back(std::make_pair(2,2));
  
  Cloud3D velodyne_cloud;
  velodyne_cloud.clear();
  
  do{
    if(cloud_id < 0) {
      cerr << "[WARNING]: cloud_id = 0!\n";
      cloud_id = 0;
    }
    
    if(cloud_id > cloud_number-1)
      break;

    if(load) {
      readVelodyneBin(velodyne_cloud, folder_path + "/"+file_list[cloud_id]);
      cerr << "loaded cloud: " << file_list[cloud_id] <<endl;
      project = true;
      load = false;
    }

    if(project) {
      projectVelodyneCloud(depth_image, velodyne_params, velodyne_cloud);
      project = false;
      pyramid = true;
    }

    if(pyramid) {
      velodyne_params.printParams();
      pdp_pyramid_generator.mutableConfig().min_depth=velodyne_params.min_depth;
      pdp_pyramid_generator.mutableConfig().max_depth=velodyne_params.max_depth;

      pdp_pyramid_generator.mutableConfig().normals_max_endpoint_distance=velodyne_params.normals_max_endpoint_distance;
      pdp_pyramid_generator.mutableConfig().normals_cross_region_range_col=velodyne_params.normals_cross_region_range_col;
      pdp_pyramid_generator.mutableConfig().normals_cross_region_range_row=velodyne_params.normals_cross_region_range_row;
      pdp_pyramid_generator.mutableConfig().normals_blur_region_size=velodyne_params.normals_blur_region_size;
      pdp_pyramid_generator.mutableConfig().rows=velodyne_params.rows;
      pdp_pyramid_generator.mutableConfig().cols=velodyne_params.cols;

      Eigen::Matrix3f camera_matrix;
      convertCameraMatrix(camera_matrix,Eigen::Vector4f(0.f,0.f,-velodyne_params.hres,-velodyne_params.vres),POSITIVE_RAYS*velodyne_params.vres,velodyne_params.cols);
      pdp_pyramid_generator.mutableConfig().camera_matrix = camera_matrix;

      RawDepthImage raw_depth_image = depth_image * 1000.f;
      RGBImage rgb_image_pece;
      rgb_image_pece.create(velodyne_params.rows,velodyne_params.cols);
      rgb_image_pece = cv::Vec3b(0,0,0);

      pdp_pyramid_generator.setImages(raw_depth_image, rgb_image_pece);
      pdp_pyramid_generator.compute();

      const PDPPyramidLevelVector& pyramid_levels=pdp_pyramid_generator.pyramid();
      const PDPPyramidLevel& pyr=pyramid_levels[0];
      total_pyramid_image = pyr.getTiledChannels();

      
      pyramid = false;
    }
    
    cv::imshow("velodyne depth", depth_image/velodyne_params.max_depth);
    cv::imshow("pyramid", total_pyramid_image);
    cv::moveWindow("pyramid", 0,300);

    char key_pressed = (char)cv::waitKey(0);
    switch(key_pressed) {
    case 'h': //print key help
      keyHelp();
      break;      
    case 'n': //next cloud
      cloud_id++;
      load = true;
      break;
    case 'b': //previous cloud
      cloud_id--;
      load = true;
      break;
    case 'r': //rows increase
      velodyne_params.rows += 4;
      velodyne_params.vres = velodyne_params.rows/VELODYNE_VFOV;
      project = true;
      break;      
    case 'e': //rows decrease
      velodyne_params.rows -= 4;
      velodyne_params.vres = velodyne_params.rows/VELODYNE_VFOV;
      project = true;
      break;      
    case 'c': //cols increase
      velodyne_params.cols += 4;
      velodyne_params.hres = velodyne_params.cols/VELODYNE_HFOV;
      project = true;
      break;      
    case 'x': //rows decrease
      velodyne_params.cols -= 4;
      velodyne_params.hres = velodyne_params.cols/VELODYNE_HFOV;
      project = true;
      break;      
    case 'l': //max_depth increase
      velodyne_params.max_depth += 0.5;
      project = true;
      break;
    case 'k': //max_depth decrease
      velodyne_params.max_depth -= 0.5;
      project = true;
      break;
    case 'f': //min_depth increase
      velodyne_params.min_depth += 0.1;
      project = true;
      break;
    case 'd': //min_depth decrease
      velodyne_params.min_depth -= 0.1;
      project = true;
      break;
    case 'p': //normals_max_endpoint_distance increase
      velodyne_params.normals_max_endpoint_distance += 0.1;
      pyramid = true;
      break;
    case 'o': //normals_max_endpoint_distance decrease
      velodyne_params.normals_max_endpoint_distance -= 0.1;
      pyramid = true;
      break;
    case 'i': //normals_cross_region_range increase
      velodyne_params.normals_cross_region_range_row += 1;
      pyramid = true;
      break;
    case 'u': //normals_cross_region_range decrease
      velodyne_params.normals_cross_region_range_row -= 1;
      pyramid = true;
      break;
    case 'w': //normals_cross_region_range increase
      velodyne_params.normals_cross_region_range_col += 1;
      pyramid = true;
      break;
    case 'q': //normals_cross_region_range decrease
      velodyne_params.normals_cross_region_range_col -= 1;
      pyramid = true;
      break;
    case 'y': //normals_blur_region_size increase
      velodyne_params.normals_blur_region_size += 1;
      pyramid = true;
      break;
    case 't': //normals_blur_region_size decrease
      velodyne_params.normals_blur_region_size -= 1;
      pyramid = true;
      break;      
    case 'g': //generate txt file with points of current cloud
      generate = true;
      go_on = false;
      break;      
    case 's': //store dataset as txtio
      store = true;
      go_on = false;
      break;
    case 27: //ESC
      go_on = false;
      break;
    }
    
  }while(go_on);

  if(generate) {
    std::cerr << "Generating txt file containing the 3D points of the current cloud\n";
    readVelodyneBin(velodyne_cloud, folder_path + "/"+file_list[cloud_id]);
    cerr << "loaded cloud: " << file_list[cloud_id] <<endl;
    projectVelodyneCloud(depth_image, velodyne_params, velodyne_cloud);

    RawDepthImage raw_depth_image = depth_image * 1000.f; //m to mm
    cv::imwrite("output_range_image.pgm", raw_depth_image);

    ofstream output_cloud_writer;
    output_cloud_writer.open("output_cloud_file.txt");
    for(int i=0; i<velodyne_cloud.size(); ++i) {
      const RichPoint3D& point = velodyne_cloud[i];
      output_cloud_writer << point.point().x() << " " << point.point().y() << " " << point.point().z() << " " << std::endl;
    }
    output_cloud_writer.close();
  }

  
  // WRITE THE DATASET IF REQUIRED BY USER
  if(store) {
    MessageWriter writer;
    if(!dataset_filename.empty()){
      writer.open(dataset_filename);
    }
    int seq = 0;
    double time = 0.f;
    Eigen::Vector4f K;
    K << VELODYNE_HFOV , VELODYNE_VFOV, -velodyne_params.hres, -velodyne_params.vres;
    const std::string topic = "velodyne_topic";
    const std::string frame = "velodyne_frame_id";



    for(cloud_id = 0; cloud_id < cloud_number; ++cloud_id) {

      readVelodyneBin(velodyne_cloud, folder_path + "/"+file_list[cloud_id]);
      cerr << "loaded cloud: " << file_list[cloud_id] <<endl;
      projectVelodyneCloud(depth_image, velodyne_params, velodyne_cloud);
    
      SphericalImageMessage* msg = new SphericalImageMessage(topic, frame, seq, time);
      msg->setCameraMatrix(K);
      RawDepthImage raw_depth_image = depth_image * 1000.f; //m to mm
      
      msg->setImage(raw_depth_image);
      msg->setDepthScale(0.001);

      writer.writeMessage(*msg);

      // THIS SUCKS, cheers Bart
      std::stringstream ss;
      ss << std::setw(8) << std::setfill('0') << seq;
      std::string seq_with_zeros = ss.str();
      std::string file_location = writer.binaryFilePrefix() + topic + "_" + seq_with_zeros + ".pgm";
        cerr << file_location << endl;
      
      cv::imwrite(file_location, raw_depth_image);


      seq++;
      time += .1;
    }

  }
  
  return 0;
}


/*
Print the Key help
*/
void keyHelp(){
  cerr << "\n**************************************\n";
  cerr << "**************KEY HELP****************\n";
  cerr << "[N/B] - next/previous cloud\n";
  cerr << "[R/E] - increase/decrease rows\n";
  cerr << "[C/X] - increase/decrease cols\n";
  cerr << "[L/K] - increase/decrease max_depth\n";
  cerr << "[F/D] - increase/decrease min_depth\n";
  cerr << "[P/O] - increase/decrease normals_max_endopoint_distance\n"; 
  cerr << "[I/U] - increase/decrease normals_cross_region_range_row\n";
  cerr << "[W/Q] - increase/decrease normals_cross_region_range_col\n";
  cerr << "[Y/T] - increase/decrease normals_blur_region_size\n";
  cerr << "[G]   - generate txt file containing point of current cloud\n";
  cerr << "[S]   - store dataset as txtio with current conf\n";
  cerr << "**************************************\n\n";

}
