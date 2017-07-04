#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srrg_projective_icp/pdp_pyramid_generator.h"
#include "srrg_projective_icp/pdp_solver.h"
#include "srrg_projective_icp/pdp_utils.h"

#include "srrg_projective_icp/test_tools/image_loader.h"
#include "srrg_projective_icp/test_tools/visualizer.h"

namespace sc = srrg_core;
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
    int _scale = 1;
    int _t_change_idx = 0;
    ChangeParam _active_change_param = ChangeParam::TRANSFORM;
    Eigen::Isometry3f _guess_T = Eigen::Isometry3f::Identity();
    sc::Vector6f _guess_t_vector = sc::Vector6f::Zero();
  };

  SolverComparison() : _params{this} {
    _solvers["I+D+N"] = new spi::PDPSolver();
    _solvers["I+D"] = new spi::PDPSolver();
    _solvers["D+N"] = new spi::PDPSolver();
    for (auto& kv : _solvers) {
      spi::PDPSolver* solver = kv.second;
      solver->config().damping = 1;
    }
    _solvers["I+D+N"]->config().omega_intensity = 1.0f;
    _solvers["I+D+N"]->config().omega_normals = 1.0f;
    _solvers["I+D+N"]->config().omega_depth = 1.0f;
    _solvers["I+D"]->config() = _solvers["I+D+N"]->config();
    _solvers["I+D"]->config().omega_normals = 0.0f;
    _solvers["D+N"]->config() = _solvers["I+D+N"]->config();
    _solvers["D+N"]->config().omega_intensity = 0.0f;
  }

  void Reset() {
    _prev_error = 0.0f;
    _iteration = 0;
    _rows = _depth_image.rows;
    _cols = _depth_image.cols;
    spi::PDPPyramidGenerator pdp_pyramid_generator;
    pdp_pyramid_generator.config().min_depth = 0.3f;
    pdp_pyramid_generator.config().max_depth = 10.0f;
    pdp_pyramid_generator.config().scales.push_back(_params.scale());

    pdp_pyramid_generator.config().rows = _rows;
    pdp_pyramid_generator.config().cols = _cols;
    pdp_pyramid_generator.config().camera_matrix = _K;

    pdp_pyramid_generator.config().normals_blur_region_size =
        _params.normal_blur_size();
    pdp_pyramid_generator.config().normals_cross_region_range =
        _params.normal_window_size();

    pdp_pyramid_generator.setImages(_prev_depth_image, _prev_rgb_image);
    pdp_pyramid_generator.compute();
    _prev_pyramid_levels = pdp_pyramid_generator.pyramid();
    pdp_pyramid_generator.setImages(_depth_image, _rgb_image);
    pdp_pyramid_generator.compute();
    _curr_pyramid_levels = pdp_pyramid_generator.pyramid();

    // visualize the new image and its derivatives
    std::string input_tag_prev = "INPUT_PREV";
    _visualizer.VisualizeImages(_prev_pyramid_levels.front(), _params.scale(),
                                _params.normal_window_size(),
                                _params.normal_blur_size(), input_tag_prev);
    _visualizer.MoveWindowIfNeeded(input_tag_prev, 0, 0, 1000, 1000);

    // reset all solvers
    for (auto& kv : _solvers) {
      const auto& key = kv.first;
      spi::PDPSolver* solver = kv.second;
      solver->setCloud(_prev_pyramid_levels.front().cloud);
      solver->setPyramidLevel(_curr_pyramid_levels.front());
      solver->setT(_params.guess_T());
      _prev_errors[key] = 0.0f;
    }
  }

  void SetCurrentImageMsgPair(const ImageMsgPair& image_msg_pair) {
    // save previous images
    _prev_depth_image = _depth_image;
    _prev_rgb_image = _rgb_image;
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
    float min_red_val = 0.1f;
    int start_y_pos = 100;
    int y_increment = 300;
    for (auto& kv : _solvers) {
      auto& key = kv.first;
      auto& solver = kv.second;
      solver->compute();
      float& prev_error = _prev_errors[key];
      float diff = fabs(prev_error - solver->totalChi());
      fprintf(stderr, "Error diff %s: %s\n", key.c_str(),
              Colored(diff, min_red_val).c_str());
      prev_error = solver->totalChi();

      srrg_core::FloatImage error_intensity=solver->getErrorImage(spi::PDPPyramidLevel::Intensity);
      srrg_core::FloatImage error_depth=solver->getErrorImage(spi::PDPPyramidLevel::Depth);
      srrg_core::Float3Image error_normals=solver->getErrorImage(spi::PDPPyramidLevel::Normals);
      srrg_core::Float5Image error_folded;
      spi::foldFloat5Image(error_folded, error_intensity, error_depth, error_normals);

      _visualizer.VisualizeErrorImage(error_folded, _iteration, key);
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

  static std::string Colored(float num, float min_red_val) {
    std::string res = "";
    if (fabs(num) < min_red_val) {
      res += DecorateGreen(std::to_string(num));
    } else {
      res += DecorateRed(std::to_string(num));
    }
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

  // solvers 0: full, 1: id solver, 2: dn solver
  std::map<std::string, spi::PDPSolver*> _solvers;
  std::map<std::string, float> _prev_errors;

  Eigen::Matrix3f _K;

  sc::RGBImage _rgb_image;
  sc::RawDepthImage _depth_image;
  sc::RGBImage _prev_rgb_image;
  sc::RawDepthImage _prev_depth_image;

  sc::Vector6f _prev_t_vector = sc::Vector6f::Zero();

  sci::PDPPyramid _prev_pyramid_levels;
  sci::PDPPyramid _curr_pyramid_levels;

  Visualizer _visualizer;

  Parameters _params;

  int _iteration = 0;

  int _rows = 0;
  int _cols = 0;

  float _prev_error = 0.0f;
};
