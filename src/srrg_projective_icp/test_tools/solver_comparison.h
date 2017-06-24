#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srrg_projective_icp/cloud_sparsifier.h"
#include "srrg_projective_icp/minimal_solver.h"
#include "srrg_projective_icp/pyramid_calculator.h"

#include "srrg_projective_icp/test_tools/image_loader.h"
#include "srrg_projective_icp/test_tools/visualizer.h"

namespace sc = srrg_core;
namespace sn = srrg_nicp;
namespace spi = srrg_projective_icp;

class SolverComparison {
 public:
  class Parameters {
   public:
    enum class ChangeParam { TRANSFORM, SCALE, NORMAL_WINDOW, NORMAL_BLUR };

    explicit Parameters(SolverComparison* parent) : _parent{parent} {}

    void ProcessKey(char key) {
      if (std::isdigit(key)) {
        _active_change_param = ChangeParam::TRANSFORM;
        PickChangeIdx(key - '0');
        return;
      }
      switch (key) {
        case 's': {
          _active_change_param = ChangeParam::SCALE;
          fprintf(stderr, "Picked 'scale' as active param\n");
          break;
        }
        case 'w': {
          _active_change_param = ChangeParam::NORMAL_WINDOW;
          fprintf(stderr, "Picked 'normal_window_size' as active param\n");
          break;
        }
        case 'b': {
          _active_change_param = ChangeParam::NORMAL_BLUR;
          fprintf(stderr, "Picked 'normal_blur_size' as active param\n");
          break;
        }
        case '+': ChangeActiveParamBy(_increment); break;
        case '-': ChangeActiveParamBy(_decrement); break;
        default:
          fprintf(stderr, "[INFO] unrecognized key '%c' pressed.\n", key);
      }
    }

    void PickChangeIdx(int idx) {
      idx -= 1;
      if (idx < 0 || idx > 5) {
        fprintf(stderr, "[ERROR]: wrong idx %d for changing transform\n", idx);
        return;
      }
      fprintf(stderr, "[INFO]: picked t vector change id: %d\n", idx);
      _t_change_idx = idx;
    }

    void ChangeActiveParamBy(int increment) {
      switch (_active_change_param) {
        case ChangeParam::TRANSFORM:
          _guess_t_vector[_t_change_idx] += 0.01f * increment;
          break;
        case ChangeParam::SCALE: {
          if (increment > 0) {
            // grow twice as big
            _scale += increment * _scale;
          } else {
            // make it half
            _scale += increment * _scale / 2;
          }
          if (_scale <= 0) { _scale = 1; }
          break;
        }
        case ChangeParam::NORMAL_BLUR: {
          _normal_blur_size += increment;
          if (_normal_blur_size < 1) { _normal_blur_size = 1; }
          break;
        }
        case ChangeParam::NORMAL_WINDOW: {
          _normal_window_size += increment;
          if (_normal_window_size < 1) { _normal_window_size = 1; }
          break;
        }
      }
      AfterGuessTransformUpdate();
    }

    int normal_blur_size() const { return _normal_blur_size; }
    int normal_window_size() const { return _normal_window_size; }
    int scale() const { return _scale; }
    const Eigen::Isometry3f guess_T() const { return _guess_T; }
    const sc::Vector6f guess_t_vector() const { return _guess_t_vector; }

   private:
    void AfterGuessTransformUpdate() {
      std::cerr << "guess_t: " << _guess_t_vector.transpose();
      fprintf(stderr, " scale: %d\n", _scale);
      _guess_T = sc::v2t(_guess_t_vector);
      if (!_parent) {
        throw std::runtime_error("nobody listens for changes in T");
      }
      _parent->Reset();
    }

    static const int _increment = 1;
    static const int _decrement = -1;

    int _normal_window_size = 5;
    int _normal_blur_size = 5;

    SolverComparison* _parent = nullptr;
    int _scale = 2;
    int _t_change_idx = 0;
    ChangeParam _active_change_param = ChangeParam::TRANSFORM;
    Eigen::Isometry3f _guess_T = Eigen::Isometry3f::Identity();
    sc::Vector6f _guess_t_vector = sc::Vector6f::Zero();
  };

  SolverComparison() : _params{this} {
    _pyramid_calculator.setDebug(false);
    _pyramid_calculator.addLevelParameter(_params.scale(), 1);
    _cloud_sparsifier.setLevelParametersVector(
        _pyramid_calculator.levelParametersVector());

    _solvers["I+D+N"] = spi::MinimalSolver();
    _solvers["I+D"] = spi::MinimalSolver();
    _solvers["D+N"] = spi::MinimalSolver();
    for (auto& kv : _solvers) {
      spi::MinimalSolver& solver = kv.second;
      solver.setDamping(1);
      solver.setChannelErrorGeneration();
    }
    _solvers["I+D+N"].setOmegas(1.f, 1.f, 1.f);
    _solvers["I+D"].setOmegas(1.f, 1.f, 0.f);
    _solvers["D+N"].setOmegas(0.f, 1.f, 1.f);
  }

  void Reset() {
    _iteration = 0;
    _rows = _depth_image.rows;
    _cols = _depth_image.cols;
    _pyramid_calculator = spi::PyramidCalculator();
    _pyramid_calculator.setCameraMatrix(_K);
    _pyramid_calculator.setDebug(false);
    _pyramid_calculator.addLevelParameter(_params.scale(), 1);
    _pyramid_calculator.setRowsCols(_rows, _cols);
    _pyramid_calculator.setImages(_prev_depth_image, _prev_rgb_image);
    _pyramid_calculator.setNormalParams(_params.normal_window_size(),
                                        _params.normal_blur_size());
    _pyramid_calculator.compute();

    _camera_info_ptr->setCameraMatrix(_K);
    _projector_ptr->setCameraInfo(_camera_info_ptr.get());
    _projector_ptr->setMinDistance(0.1f);
    _projector_ptr->setMaxDistance(10.0f);

    // visualize the new image and its derivatives
    std::string input_tag = "INPUT_PREV";
    _visualizer.VisualizeImages(
        _pyramid_calculator.fullImageVector().front(),
        _pyramid_calculator.fullImageDerivativeRowVector().front(),
        _pyramid_calculator.fullImageDerivativeColVector().front(),
        _params.scale(), _params.normal_window_size(),
        _params.normal_blur_size(), input_tag);
    _visualizer.MoveWindowIfNeeded(input_tag, 0, 100, 1000, 1000);

    sc::RGBImage gray_image_fuck = grayFromRgb(_rgb_image);
    _projector_ptr->unproject(_cloud, _depth_image, gray_image_fuck);
    _cloud.transformInPlace(_params.guess_T());
    _cloud_sparsifier.setLevelParametersVector(
        _pyramid_calculator.levelParametersVector());
    _cloud_sparsifier.setCameraMatrix(_K);
    _cloud_sparsifier.setRowsCols(_rows, _cols);
    _cloud_sparsifier.setCloud(_cloud);
    _cloud_sparsifier.compute();

    // reset all solvers
    for (auto& kv : _solvers) {
      spi::MinimalSolver& solver = kv.second;
      solver.resetT();
      solver.setMinMaxDepth(_projector_ptr->minDistance(),
                            _projector_ptr->maxDistance());
      solver.setFullImage(_pyramid_calculator.fullImageVector().front());
      solver.setCameraMatrix(_pyramid_calculator.cameraMatrixVector().front());
      solver.setDerivativeRows(
          _pyramid_calculator.fullImageDerivativeRowVector().front());
      solver.setDerivativeCols(
          _pyramid_calculator.fullImageDerivativeColVector().front());
      solver.setCloud(_cloud_sparsifier.cloudsVector().front());
    }
  }

  void SetCurrentImageMsgPair(const ImageMsgPair& image_msg_pair) {
    // save previous images
    _prev_depth_image = _depth_image;
    _prev_rgb_image = _rgb_image;
    _prev_cloud = _cloud;
    // now set current
    _depth_image = image_msg_pair.depth_msg()->image();
    _rgb_image = image_msg_pair.rgb_msg()->image();
    _K = image_msg_pair.depth_msg()->cameraMatrix();
    // we have changed the images. Reset everything.
    if (_prev_depth_image.rows < 1) {
      fprintf(stderr, "load another image to init previous one\n");
      return;
    }
    Reset();
  }

  void SingleIteration() {
    _iteration++;
    float min_red_val = 0.01f;
    std::cerr << "T:     " << _params.guess_t_vector().transpose() << std::endl;
    int start_y_pos = 100;
    int y_increment = 300;
    for (auto& kv : _solvers) {
      auto& key = kv.first;
      auto& solver = kv.second;
      solver.compute();
      const Eigen::Isometry3f& T = _params.guess_T() * solver.T();
      std::string colored_t = Colored(sc::t2v(T), min_red_val);
      fprintf(stderr, "%s : %s\n", key.c_str(), colored_t.c_str());
      sc::Vector6f diff_vector = sc::t2v(solver.T()) - _prev_t_vector;
      _prev_t_vector = sc::t2v(solver.T());
      std::string colored_t_diff = Colored(diff_vector, min_red_val);
      fprintf(stderr, "diff %s : %s\n", key.c_str(), colored_t_diff.c_str());
      _visualizer.VisualizeErrorImage(solver.channelErrorImage(), _iteration,
                                      key);
      _visualizer.MoveWindowIfNeeded(key, 1000, start_y_pos, 900, 300);
      start_y_pos += y_increment;
    }
  }

  Parameters& params() { return _params; }

 private:
  static std::string DecorateRed(const std::string& str) {
    std::string res = "\033[22;31;1m" + str + "\033[0m";
    return res;
  }

  static std::string DecorateGreen(const std::string& str) {
    std::string res = "\033[22;32;1m" + str + "\033[0m";
    return res;
  }

  static std::string Colored(const sc::Vector6f& t, float min_red_val) {
    std::string res = "";
    for (int i = 0; i < t.size(); ++i) {
      if (fabs(t(i)) < min_red_val) {
        res += DecorateGreen(std::to_string(t(i)));
      } else {
        res += DecorateRed(std::to_string(t(i)));
      }
      res += " ";
    }
    return res;
  }

  cv::Mat grayFromRgb(const sc::RGBImage& rgb_image) {
    // replicate the gray image computed with cvtColor in
    // every channel of the RGBImage
    // bad programming, but effective
    cv::Mat gray_image;
    cv::cvtColor(rgb_image, gray_image, CV_RGB2GRAY);
    std::vector<cv::Mat> gray_array(3);
    gray_array[0] = gray_array[1] = gray_array[2] = gray_image;
    sc::RGBImage gray_image_fuck;
    cv::merge(gray_array, gray_image_fuck);
    return gray_image_fuck;
  }

  std::unique_ptr<sc::PinholeCameraInfo> _camera_info_ptr =
      std::unique_ptr<sc::PinholeCameraInfo>(new sc::PinholeCameraInfo);
  std::unique_ptr<sn::PinholeProjector> _projector_ptr =
      std::unique_ptr<sn::PinholeProjector>(new sn::PinholeProjector);

  spi::PyramidCalculator _pyramid_calculator;
  spi::CloudSparsifier _cloud_sparsifier;

  // solvers 0: full, 1: id solver, 2: dn solver
  std::map<std::string, spi::MinimalSolver> _solvers;

  Eigen::Matrix3f _K;

  sc::Cloud3D _cloud;
  sc::Cloud3D _prev_cloud;
  sc::RGBImage _rgb_image;
  sc::RawDepthImage _depth_image;
  sc::RGBImage _prev_rgb_image;
  sc::RawDepthImage _prev_depth_image;

  sc::Vector6f _prev_t_vector = sc::Vector6f::Zero();

  Visualizer _visualizer;

  Parameters _params;

  int _iteration = 0;

  int _rows = 0;
  int _cols = 0;
};
