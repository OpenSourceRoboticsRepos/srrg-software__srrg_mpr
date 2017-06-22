#include <iostream>
#include <vector>

#include <opencv2/opencv.hpp>

#include "srrg_projective_icp/test_tools/image_loader.h"
#include "srrg_projective_icp/test_tools/solver_comparison.h"

#include "tclap/CmdLine.h"

using namespace std;

class MainLoop {
 public:
  MainLoop(SolverComparison* solver_comparer, ImageLoader* loader)
      : _solver_comparer{solver_comparer}, _loader{loader} {}

  void ProcessKey(char key) {
    if (std::isdigit(key)) {
      _solver_comparer->params().PickChangeIdx(key - '0');
      return;
    }
    switch (key) {
      case '+': _solver_comparer->params().IncrementT(); break;
      case '-': _solver_comparer->params().DecrementT(); break;
      case ' ': _solver_comparer->SingleIteration(); break;
      case 'r': _solver_comparer->Reset(); break;
    }
  }
  void Run() {
    if (!_solver_comparer || !_loader) {
      std::runtime_error("main loop not initialized correctly.");
    }
    // set first image pair
    _solver_comparer->SetCurrentImageMsgPair(_loader->GetNextImagePair());
    // process incoming events
    while (true) {
      char pressed_key = cv::waitKey();
      switch (pressed_key) {
        case '\e':
        case '\n': return;
        case 'n': {
          _solver_comparer->SetCurrentImageMsgPair(_loader->GetNextImagePair());
          break;
        }
        default: ProcessKey(pressed_key);
      }
    }
  }

 private:
  SolverComparison* _solver_comparer = nullptr;
  ImageLoader* _loader = nullptr;
};

int main(int argc, char** argv) {
  std::vector<std::string> depth_topics;
  std::vector<std::string> rgb_topics;

  TCLAP::CmdLine cmd("Test aligning TUM images.", ' ', "1.0");
  TCLAP::ValueArg<string> depth_topic_param(
      "t", "depth_ref", "depth topic.", false, "/camera/depth/image", "string");
  TCLAP::ValueArg<string> rgb_topic_param("c", "rgbt", "rgb topic.", false,
                                          "/camera/rgb/image_color", "string");
  TCLAP::SwitchArg verbose_arg("v", "verbose", "Make solver verbose.", false);
  TCLAP::UnlabeledValueArg<string> input_file_param(
      "input_file", "An input file with data.", true, "", "string");

  cmd.add(depth_topic_param);
  cmd.add(rgb_topic_param);
  cmd.add(verbose_arg);
  cmd.add(input_file_param);
  cmd.parse(argc, argv);

  bool solver_verbosity = verbose_arg.getValue();
  string filename = input_file_param.getValue();
  if (filename.empty()) {
    fprintf(stderr, "[ERROR]: no filename to read.\n");
    return 1;
  }

  // fill available topics
  depth_topics.push_back(depth_topic_param.getValue());
  rgb_topics.push_back(rgb_topic_param.getValue());

  SolverComparison solver_comparison;
  ImageLoader image_loader(filename, depth_topics, rgb_topics);

  MainLoop loop(&solver_comparison, &image_loader);
  loop.Run();
  return 0;
}
