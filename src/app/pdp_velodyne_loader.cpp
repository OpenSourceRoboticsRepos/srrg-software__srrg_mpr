#include <Eigen/Core>

#include <opencv/cv.h>
#include <opencv/highgui.h>

#include <srrg_types/cloud_3d.h>
#include <srrg_system_utils/system_utils.h>

#include <iostream>
#include <vector>
#include "srrg_projective_icp/pdp_pyramid_generator.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/pdp_utils.h"

#include <dirent.h> //to folder navigation

using namespace std;
using namespace srrg_core;
using namespace srrg_projective_icp;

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
  void printParams(){
    printf("image_dim: [%d x %d]   depth_range: [%f - %f]   res h-v: [%f - %f]\n",rows,cols,min_depth,max_depth,hres,vres);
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
  convertCameraMatrix(camera_matrix,Eigen::Vector4f(0.f,0.f,hres,vres),rows,cols);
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

    int irow = cvRound(image_point.y());
    int icol = cvRound(image_point.x());
    if(irow < 0 || irow > rows || icol < 0 || icol > cols)
      continue;

    depth_image.at<float>(irow, icol) = depth/max_depth; 
  }
}

const char* banner[] = {
  "\n\nUsage:   rosrun srrg_projective_icp pdp_velodyne_loader <directory-with-bin>"
  "\n",
  "Example:   ", "Options:\n", "------------------------------------------\n",
  "-h                          this help\n", 0};


int main(int argc, char** argv) {

  std::string folder_path = "";

  int c=1;
  while(c < argc) {
    if(!strcmp(argv[c],"-h")) {
      printBanner(banner);
      return 1;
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
  
  FloatImage depth_image;
  VelodyneParams velodyne_params;
  velodyne_params.rows = 120;
  velodyne_params.cols = 720;
  velodyne_params.min_depth = 1.5;
  velodyne_params.max_depth = 30;
  velodyne_params.hres = velodyne_params.cols/(360.0*3.14/180.0);
  velodyne_params.vres = velodyne_params.rows/(30.0*3.14/180.0);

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
      cerr << "loading cloud: " << file_list[cloud_id] <<endl;
      readVelodyneBin(velodyne_cloud, folder_path + "/"+file_list[cloud_id]);
      cerr << "loaded cloud: " << file_list[cloud_id] <<endl;
      project = true;
      load = false;
    }

    if(project) {
      projectVelodyneCloud(depth_image, velodyne_params, velodyne_cloud);
      project = false;
    }

    cv::imshow("velodyne depth", depth_image);
    char key_pressed = (char)cv::waitKey(0);
    switch(key_pressed) {
    case 'n':
      cloud_id++;
      load = true;
      break;
    case 'b':
      cloud_id--;
      load = true;
      break;
    case 27: //ESC
      go_on = false;
      break;
    }
    
  }while(go_on);
  
  return 0;
}
