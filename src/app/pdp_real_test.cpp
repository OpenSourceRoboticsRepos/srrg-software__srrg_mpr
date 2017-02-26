#include <assert.h>
#include "../srrg_projective_icp/pdp_defs.h"
#include "../srrg_projective_icp/p3p_camera.h"
#include "../srrg_projective_icp/pdp_solver.h"
#include "../srrg_projective_icp/points_utils.h"
#include "../srrg_projective_icp/utils.h"

#include "opencv2/imgproc/imgproc.hpp"

using namespace std;
using namespace srrg_projective_icp;


const char* banner[]={
  " pdp_real_solver test.png",
  " move the observer with [i,j,k,l]",
  " spacebar to trigger one optimization round",
  " ESC to quit",
  0
};

// construct a solver
PDPSolver solver;

void getSurfaceFromImage(Vector4fVector& world_points,
			 Vector3fVector& world_points_normals,
			 Float3Image& depth_image_normals,
			 FloatImage& depth_image,
			 FloatImage& color_image,
			 int rows,
			 int cols,
			 const Eigen::Matrix3f& camera_matrix,
			 const cv::Mat& depth_image_int) {
  cv::Mat mapping_image;

  Eigen::Matrix3f inverse_camera_matrix=camera_matrix.inverse();

  depth_image.create(rows, cols);
  world_points.resize(rows*cols);
  world_points_normals.resize(rows*cols);
  depth_image_normals.create(rows, cols);
  color_image.create(rows, cols);

  mapping_image.create(rows, cols, CV_32S);

  float color_ratio = 255/5;
  int k=0;
  for (int r=0; r<rows; r++)
    for (int c=0; c<cols; c++) {
      int depth_int = depth_image_int.at<unsigned short>(r,c);
      float d = (float)depth_int/(float)1000;
      //    std::cerr << " " << d;
      depth_image.at<float>(r,c)=d;
      float color = 255 - d*color_ratio;
      color_image.at<float>(r,c)=round(color);
      mapping_image.at<int>(r,c)=k;

      world_points[k].head(3) =inverse_camera_matrix*Eigen::Vector3f(c*d,r*d,d);
      world_points[k](3) = round(color); //color
      k++;
    }

  cv::Mat grad_x, grad_y;
  /// Gradient X
  cv::Sobel( depth_image, grad_x, CV_32F, 1, 0, 3, 1, 0, cv::BORDER_DEFAULT );
  /// Gradient Y
  cv::Sobel( depth_image, grad_y, CV_32F, 0, 1, 3, 1, 0, cv::BORDER_DEFAULT );
  cv::imshow("abs_grad_y", grad_y);
  cv::imshow("abs_grad_x", grad_x);
  cv::imshow("depth_scaled", depth_image/10);
  cv::imshow("color_image", color_image/255);
  //  std::cerr << color_image;

  k = 0;
  for(int x = 0; x < rows; ++x) {
    for (int y = 0; y < cols; ++y) {
      if (x == 0 || y == 0 || x > rows - 2 || y > cols - 2) {
	cv::Vec3f empty(0, 0, 0);
	depth_image_normals.at<cv::Vec3f>(x, y) = empty;
	world_points_normals[k] = Eigen::Vector3f(0, 0, 0);
      } else {
	Eigen::Vector3f diff_x =
	  world_points[mapping_image.at<int>(x + 1, y)].head(3) - world_points[mapping_image.at<int>(x - 1, y)].head(3);
	Eigen::Vector3f diff_y =
	  world_points[mapping_image.at<int>(x, y + 1)].head(3) - world_points[mapping_image.at<int>(x, y - 1)].head(3);

	Eigen::Vector3f normale = diff_x.cross(diff_y).normalized();

	cv::Vec3f n(normale.x(), normale.y(), normale.z());
	depth_image_normals.at<cv::Vec3f>(x, y) = n;
	world_points_normals[k] = normale;

      }
      k++;
    }
  }
}


int main (int argc, char** argv) {
  printBanner(banner);

  cv::Mat depth_image_int = cv::imread(argv[1], CV_LOAD_IMAGE_UNCHANGED);
  cv::imshow("loaded depth image", depth_image_int*10);
  //cv::Mat depth_image_curr = cv::imread(argv[2], CV_LOAD_IMAGE_UNCHANGED);
  //  FloatImage depth_image_ref;
  //convert_16UC1_to_32FC1(depth_image_ref, depth_image_int);

  
  Eigen::Matrix3f camera_matrix;
  camera_matrix <<
    /*     150, 0, 240,
     0, 150, 320,
     0, 0, 1;*/
  525, 0, 319.5, 
    0, 525, 239.5, 
    0, 0, 1;

  int cols=640;
  int rows=480; 

  Vector4fVector world_points;
  Vector3fVector world_points_normals;
  FloatImage reference_depth_image, reference_color_image;
  Float3Image reference_depth_image_normals;

  
  getSurfaceFromImage(world_points, world_points_normals, reference_depth_image_normals, reference_depth_image, reference_color_image, rows, cols, camera_matrix, depth_image_int);

  cerr << "depth original\n " << depth_image_int.at<unsigned short>(320,100)<< std::endl;
  cerr << "depth float\n " << reference_depth_image.at<float>(320,100) << std::endl;
  
  
  //  makeCoolSurface(world_points, world_points_normals, reference_depth_image_normals, reference_depth_image, reference_color_image,rows,cols,camera_matrix);

  cerr << "Generated Model with " << world_points.size() << " points" << endl;

  // we test the projection
  Camera cam(rows, cols, camera_matrix);
  cam.updateImageDirections();
  Vector4fVector reference_image_points;


  // the bottom line projects all points of the image in the current frame
  cam.projectPoints(reference_image_points, world_points, true);


  cv::namedWindow("pdp_solver_test");

  char key=0;
  const char ESC_key=27;

  solver.setKernelThreshold(10000);
  bool init_done = false;
  while (key!=ESC_key) {
    // project the points on the image plane
    RGBImage shown_image(rows,cols);
    shown_image=cv::Vec3b(255,255,255);

    Vector4fVector current_image_points;
    const bool keep_indices=true;
    double t_start_projection=getTime();
    cam.projectPoints(current_image_points, world_points, keep_indices);
    double t_end_projection=getTime();

    drawPoints(shown_image,reference_image_points,1);
    drawPoints(shown_image,current_image_points,1);

    cv::imshow("pdp_solver_test", shown_image);
    Eigen::Isometry3f motion=Eigen::Isometry3f::Identity();
    float dr=0.005;
    float dt=0.005;
    key=cv::waitKey(0);
    double t_start_solve=0;
    double t_end_solve=0;
    switch(key) {
    case 'i': motion.translation()=Eigen::Vector3f(0,0,-dt); break;
    case 'k': motion.translation()=Eigen::Vector3f(0,0,dt); break;
    case 'j': motion.linear()=Ry(dr); break;
    case 'l': motion.linear()=Ry(-dr); break;
    case ' ': {
      motion.setIdentity();
      t_start_solve=getTime();
      solver.init(cam, world_points, world_points_normals, reference_image_points, reference_depth_image,
		  reference_color_image,
		  reference_depth_image_normals);
      solver.oneRound(false);
      cam=solver.camera();
      t_end_solve=getTime();
    }
    default: ;
    }
    cam.setWorldToCameraPose(motion*cam.worldToCameraPose());
    cerr << "projection took: " << (t_end_projection-t_start_projection) << " ms" << endl;
    cerr << "solve took: " << (t_end_solve-t_start_solve) << " ms" << endl;
  }

}
