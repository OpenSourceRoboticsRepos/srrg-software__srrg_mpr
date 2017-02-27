#include "../srrg_projective_icp/p3p_camera.h"
#include "../srrg_projective_icp/pdp_defs.h"
#include "../srrg_projective_icp/pdp_solver.h"
#include "../srrg_projective_icp/points_utils.h"
#include "../srrg_projective_icp/utils.h"
#include <assert.h>

#include <qapplication.h>
#include "opencv2/imgproc/imgproc.hpp"
#include <srrg_core_map/cloud.h>
#include <srrg_core_map/pinhole_camera_info.h>
#include <srrg_core_map_viewers/cloud_viewer.h>
#include <srrg_nicp/pinhole_projector.h>

using namespace std;
using namespace srrg_projective_icp;
using namespace srrg_nicp;
using namespace srrg_core_map;

// construct a solver
PDPSolver solver;

class PDPAlignerViewer : public srrg_core_map_gui::CloudViewer {

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
  PDPAlignerViewer(const int rows, const int cols,
                   const Eigen::Matrix3f &camera_matrix,
                   const cv::Mat &depth_image_int,
                   const cv::Mat &ref_gray_image,
                   const cv::Mat &moving_image_int,
                   const cv::Mat &moving_gray_image, Cloud *ref_cloud_ptr,
                   Cloud *curr_cloud_ptr) {
    _motion.setIdentity();
    _dt = 0.005;
    _dr = 0.005;
    _camera_matrix = camera_matrix;
    _rows = rows;
    _cols = cols;
    _cam = Camera(_rows, _cols, _camera_matrix);
    _depth_image_int = depth_image_int;
    _ref_gray_image = ref_gray_image;
    _moving_image_int = moving_image_int;
    _moving_gray_image = moving_gray_image;
    _ref_cloud_ptr = ref_cloud_ptr;
    _curr_cloud_ptr = curr_cloud_ptr;
    cv::namedWindow("pdp_solver_test");
    computeData();
  }

  // intercept key
  void keyPressEvent(QKeyEvent *e) {
    if (e->key() == Qt::Key_X) {
      align();
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_I) {
      _motion.translation() = Eigen::Vector3f(0, 0, -_dt);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_J) {
      _motion.linear() = Ry(_dr);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_K) {
      _motion.translation() = Eigen::Vector3f(0, 0, _dt);
      updateCamera();
      return;
    }
    if (e->key() == Qt::Key_L) {
      _motion.linear() = Ry(-_dr);
      updateCamera();
      return;
    }
    CloudViewer::keyPressEvent(e);
  }

  void align() {

    _motion.setIdentity();
    // t_start_solve=getTime();
    _solver.init(_cam, _world_points, _world_points_normals,
                 _reference_image_points, _reference_depth_image,
                 _reference_color_image, _reference_depth_image_normals);
    _solver.oneRound(false);
    _cam = _solver.camera();
    // t_end_solve=getTime();
    updateCamera();
  }

  void updateCamera() {
    _cam.setWorldToCameraPose(_motion * _cam.worldToCameraPose());

    Eigen::Isometry3f &reference_transform = _clouds[_ref_cloud_ptr];
    Eigen::Isometry3f &current_transform = _clouds[_curr_cloud_ptr];
    reference_transform = _cam.worldToCameraPose().inverse();
    updateGL();

    RGBImage shown_image(_rows, _cols);
    shown_image = cv::Vec3b(255, 255, 255);

    Vector4fVector current_image_points;
    const bool keep_indices = true;
    // double t_start_projection=getTime();
    _cam.projectPoints(current_image_points, _world_points, keep_indices);
    // double t_end_projection=getTime();

    drawPoints(shown_image, _reference_image_points, 1);
    drawPoints(shown_image, current_image_points, 1);
    cv::imshow("pdp_solver_test", shown_image);
  }

  void getSurfaceFromImage(Vector4fVector &world_points,
                           Vector3fVector &world_points_normals,
                           Float3Image &depth_image_normals,
                           FloatImage &depth_image, FloatImage &color_image,
                           int rows, int cols,
                           const Eigen::Matrix3f &camera_matrix,
                           const cv::Mat &depth_image_int,
                           const cv::Mat &gray_image) {
    cv::Mat mapping_image;

    Eigen::Matrix3f inverse_camera_matrix = camera_matrix.inverse();

    depth_image.create(rows, cols);
    world_points.resize(rows * cols);
    world_points_normals.resize(rows * cols);
    depth_image_normals.create(rows, cols);
    color_image.create(rows, cols);

    mapping_image.create(rows, cols, CV_32S);

    float color_ratio = 255 / 5;
    int k = 0;
    for (int r = 0; r < rows; r++)
      for (int c = 0; c < cols; c++) {
        int depth_int = depth_image_int.at<unsigned short>(r, c);
        float d = (float)depth_int / (float)1000;
        //    std::cerr << " " << d;
        depth_image.at<float>(r, c) = d;
        float color =
            /*255 - d*color_ratio;//*/ (float)gray_image.at<uchar>(r, c);
        color_image.at<float>(r, c) = round(color);
        mapping_image.at<int>(r, c) = k;

        world_points[k].head(3) =
            inverse_camera_matrix * Eigen::Vector3f(c * d, r * d, d);
        world_points[k](3) = round(color); // color
        k++;
      }

    cv::Mat grad_x, grad_y;
    /// Gradient X
    cv::Sobel(depth_image, grad_x, CV_32F, 1, 0, 3, 1, 0, cv::BORDER_DEFAULT);
    /// Gradient Y
    cv::Sobel(depth_image, grad_y, CV_32F, 0, 1, 3, 1, 0, cv::BORDER_DEFAULT);
    cv::imshow("abs_grad_y", grad_y);
    cv::imshow("abs_grad_x", grad_x);
    cv::imshow("depth_scaled", depth_image / 10);
    cv::imshow("color_image", color_image / 255);

    k = 0;
    for (int x = 0; x < rows; ++x) {
      for (int y = 0; y < cols; ++y) {
        if (x == 0 || y == 0 || x > rows - 2 || y > cols - 2) {
          cv::Vec3f empty(0, 0, 0);
          depth_image_normals.at<cv::Vec3f>(x, y) = empty;
          world_points_normals[k] = Eigen::Vector3f(0, 0, 0);
        } else {
          Eigen::Vector3f diff_x =
              world_points[mapping_image.at<int>(x + 1, y)].head(3) -
              world_points[mapping_image.at<int>(x - 1, y)].head(3);
          Eigen::Vector3f diff_y =
              world_points[mapping_image.at<int>(x, y + 1)].head(3) -
              world_points[mapping_image.at<int>(x, y - 1)].head(3);

          Eigen::Vector3f normale = diff_x.cross(diff_y).normalized();

          cv::Vec3f n(normale.x(), normale.y(), normale.z());
          depth_image_normals.at<cv::Vec3f>(x, y) = n;
          world_points_normals[k] = normale;
        }
        k++;
      }
    }
  }

  void computeData() {
    // reference depth_img
    Vector4fVector ref_world_points;
    Vector3fVector ref_world_points_normals;
    getSurfaceFromImage(ref_world_points, ref_world_points_normals,
                        _reference_depth_image_normals, _reference_depth_image,
                        _reference_color_image, _rows, _cols, _camera_matrix,
                        _depth_image_int, _ref_gray_image);

    // current depth_img
    FloatImage current_depth_image, current_color_image;
    Float3Image current_depth_image_normals;
    getSurfaceFromImage(_world_points, _world_points_normals,
                        current_depth_image_normals, current_depth_image,
                        current_color_image, _rows, _cols, _camera_matrix,
                        _moving_image_int, _moving_gray_image);

    _cam.updateImageDirections();
    // the bottom line projects all points of the image in the current frame
    _cam.projectPoints(_reference_image_points, _world_points, true);
    _solver.setKernelThreshold(10000);
  }

  Eigen::Matrix3f _camera_matrix;
  int _rows;
  int _cols;
  Eigen::Isometry3f _motion;
  float _dt;
  float _dr;
  Camera _cam;
  PDPSolver _solver;
  cv::Mat _depth_image_int, _moving_image_int;
  cv::Mat _ref_gray_image, _moving_gray_image;
  Vector4fVector _world_points;
  Vector3fVector _world_points_normals;
  FloatImage _reference_depth_image, _reference_color_image;
  Float3Image _reference_depth_image_normals;
  Vector4fVector _reference_image_points;
  Cloud *_ref_cloud_ptr;
  Cloud *_curr_cloud_ptr;
};

void scaleCamera(Eigen::Matrix3f &camera_matrix, int &rows, int &cols,
                 const float &scale_factor) {

  camera_matrix.block<2, 3>(0, 0) *= scale_factor;
  rows *= scale_factor;
  cols *= scale_factor;
}

const char *banner[] = {
    " pdp_real_solver depth1.pgm color1.png depth2.pgm color2.png",
    " move the observer with [i,j,k,l]",
    " x key to trigger one optimization round", " ESC to quit", 0};

int main(int argc, char **argv) {
  if (argc < 2 || !strcmp(argv[1], "-h")) {
    printBanner(banner);
    return 0;
  }

  cv::Mat ref_depth_image = cv::imread(argv[1], CV_LOAD_IMAGE_UNCHANGED);
  cv::Mat ref_color_image = cv::imread(argv[2], 1);
  cv::Mat curr_depth_image = cv::imread(argv[3], CV_LOAD_IMAGE_UNCHANGED);
  cv::Mat curr_color_image = cv::imread(argv[4], 1);

  cv::Mat ref_gray_image, curr_gray_image;
  cv::cvtColor(ref_color_image, ref_gray_image, CV_BGR2GRAY);
  cv::cvtColor(curr_color_image, curr_gray_image, CV_BGR2GRAY);

  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));
  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));
  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));
  cv::blur(ref_gray_image, ref_gray_image, cv::Size(3, 3));
  cv::blur(curr_gray_image, curr_gray_image, cv::Size(3, 3));

  cv::imshow("scaled loaded reference depth image", ref_depth_image * 10);
  cv::imshow("loaded reference color image", ref_color_image);
  cv::imshow("loaded reference gray image", ref_gray_image);
  cv::imshow("scaled loaded current depth image", curr_depth_image * 10);
  cv::imshow("loaded current color image", curr_color_image);
  cv::imshow("loaded current gray image", curr_gray_image);
  cv::waitKey(0);

  Eigen::Matrix3f camera_matrix;
  camera_matrix << 285.171, 0, 160, 0, 285.171, 120, 0, 0, 1;

  int cols = 320;
  int rows = 240;

  float scale_factor = 1;
  scaleCamera(camera_matrix, rows, cols, scale_factor);

  // THIS IS ONLY FOR 3D VISUALIZATION
  PinholeProjector *projector_ptr = new PinholeProjector();
  PinholeCameraInfo *base_camera_info =
      new PinholeCameraInfo("camera", "camera_frame", camera_matrix);

  projector_ptr->setCameraInfo(base_camera_info);
  projector_ptr->setImageSize(rows, cols);

  Cloud *ref_cloud_ptr = new Cloud();
  Cloud *curr_cloud_ptr = new Cloud();
  projector_ptr->unproject(*ref_cloud_ptr, ref_depth_image, ref_color_image);
  projector_ptr->unproject(*curr_cloud_ptr, curr_depth_image, curr_color_image);

  std::list<Cloud *> clouds;
  clouds.push_back(ref_cloud_ptr);
  clouds.push_back(curr_cloud_ptr);

  QApplication app(argc, argv);
  PDPAlignerViewer viewer(rows, cols, camera_matrix, ref_depth_image,
                          ref_gray_image, curr_depth_image, curr_gray_image,
                          ref_cloud_ptr, curr_cloud_ptr);

  for (std::list<Cloud *>::iterator it = clouds.begin(); it != clouds.end();
       ++it) {
    viewer.addCloud(*it);
  }

  viewer.show();
  app.exec();

  return 0;
}
