#include "srrg_types/defs.h"
#include "srrg_projective_icp/pdp_stats.h"
#include "srrg_boss/deserializer.h"
#include "srrg_boss/serializable.h"

#include "matplotlib-cpp/matplotlibcpp.h"

using namespace std;
using namespace srrg_projective_icp;
using namespace srrg_boss;
using namespace srrg_core;

namespace plt = matplotlibcpp;


const char* banner[] = {
    "\n\nUsage:   pdp_log_loader file_stats.boss"
    "\n",
    "Example:   ", "Options:\n", "------------------------------------------\n",
    "pdp_log_loader  <string>   depth image topic name, as in the txtio file",
    "-h                          this help\n", 0};


struct LevelExtremas {
  int inl_min = std::numeric_limits<int>::max();;
  int inl_max = std::numeric_limits<int>::min();
  float chi_min = std::numeric_limits<float>::max();
  float chi_max = std::numeric_limits<float>::min();
  float chi_over_inl_min = std::numeric_limits<float>::max();
  float chi_over_inl_max = std::numeric_limits<float>::min();;
};

void computeLevelExtremas(LevelExtremas & e,
              const PDPLevelStats & level){
  for (int i=0; i<level.iterations.size(); i++){
    const PDPIterationStats& it_stats=level.iterations[i];
    int inl =  level.iterations[i].num_inliers;
    float chi = level.iterations[i].chi;
    e.inl_min = std::min(e.inl_min, inl);
    e.inl_max = std::max(e.inl_max, inl);
    e.chi_min = std::min(e.chi_min, chi);
    e.chi_max = std::max(e. chi_max, chi);
    if (level.iterations[i].num_inliers) {
      float chi_over_inl = chi/inl;
      e.chi_over_inl_min = std::min(e.chi_min, chi_over_inl);
      e.chi_over_inl_max = std::max(e.chi_max, chi_over_inl);
    }
  }
}

std::vector<LevelExtremas> analyzeExtremas(const std::vector<PDPStats*>& total_stats){
  std::vector<LevelExtremas> level_extremas;
  for (size_t i=1; i<total_stats.size(); ++i) {
    const PDPStats& stats=*total_stats[i];
    for (int l=0; l<stats.size(); ++l) {
      if (level_extremas.size()<=l){
    LevelExtremas e;
    level_extremas.push_back(e);
      }
      computeLevelExtremas(*level_extremas.rbegin(), stats[l]);
    }
  }
  return level_extremas;
}


void plotStatsLevel(const PDPLevelStats& level_stat){
    LevelExtremas e;
    computeLevelExtremas(e, level_stat);
    cerr << "inliers { min:" << e.inl_min << " max:" << e.inl_max << "}, ";
    cerr << "chi     { min:" << e.chi_min << " max:" << e.chi_max << "}, ";
    cerr << "chi/inl     { min:" << e.chi_over_inl_min << " max:"
         << e.chi_over_inl_max << "}, ";
    cerr << endl;

    int num_iterations = level_stat.iterations.size();

    std::vector<float> chi_values(num_iterations);
    std::vector<float> x_axis(num_iterations);
    std::vector<float> inliers_value(num_iterations);

    for(int i=0; i<num_iterations; ++i) {
        const PDPIterationStats& it_stats = level_stat.iterations[i];
        chi_values[i] = it_stats.chi;
        x_axis[i] = float(i);
        inliers_value[i] = it_stats.num_inliers;
    }

    plt::subplot(2,1,1);
    plt::plot(x_axis, chi_values, "-go");
    plt::title("chi^2 evolution");
    plt::xlabel("iterations");
    plt::ylabel("chi^2");
    plt::grid(true);
    plt::subplot(2,1,2);
    plt::plot(x_axis, inliers_value, "-bo");
    plt::title("Number of Inliers evolution");
    plt::xlabel("iterations");
    plt::ylabel("number of inliers");
    plt::grid(true);


}

int main(int argc, char** argv){
    std::vector<PDPStats*> total_stats;
    Deserializer des;
    des.setFilePath(argv[1]);
    while ( Serializable* o=des.readObject() ){
        total_stats.push_back(dynamic_cast<PDPStats*>(o));
    }
    cerr << "loaded " << total_stats.size() << " elements" << endl;

    cerr << "analyzing... ";
    std::vector<LevelExtremas> level_extremas = analyzeExtremas(total_stats);
    cerr << "done /n";

    cerr << "num levels= " << level_extremas.size() << endl;
    for (int l=0; l<level_extremas.size(); ++l) {
      const LevelExtremas& e=level_extremas[l];
      cerr << "Level " << l << endl;
      cerr << "inliers { min:" << e.inl_min << " max:" << e.inl_max << "}, ";
      cerr << "chi     { min:" << e.chi_min << " max:" << e.chi_max << "}, ";
      cerr << "chi/inl     { min:" << e.chi_over_inl_min << " max:"
       << e.chi_over_inl_max << "}, ";
      cerr << endl;
    }

    int num_frame=1;
    int num_level=level_extremas.size()-1;
    RGBImage stats_image;
    stats_image.create(30,30);
    bool run=true;

    while(run) {
      stats_image=cv::Vec3b(255,255,255);
      const PDPStats& stat = *total_stats[num_frame];
      const PDPLevelStats& level=stat[num_level];
      plotStatsLevel(level);
      cerr << "num_frame: " << num_frame << " num_level: " << num_level << endl;

      cv::imshow("stats", stats_image);
      plt::show();

      unsigned char c = cv::waitKey(0);
      switch(c) {
      case 27:
        run=false;
        break;
      case '+':
        num_level++;
        if (num_level >= stat.size())
      num_level = stat.size()-1;
        break;
      case '-':
        num_level--;
        if (num_level <0)
      num_level = 0;
        break;
      case 'n':
        num_frame++;
        if (num_frame >= total_stats.size() )
      num_frame = total_stats.size()-1;
        break;
      case 'p':
        num_frame--;
        if (num_frame<1)
      num_frame = 1;
        break;
      }
    }

    return 0;
  }
//    const int n=10;
//    std::vector<float> x(n);
//    std::vector<float> y(n);

//    for(int i=0; i<n; ++i) {
//        x[i] = i + 0.1f;
//        y[i] = i + 0.2f;
//    }

//    plt::plot(x,y,"-r");

//    plt::title("la fregna della mamma");
//    plt::xlabel("pertiche");
//    plt::ylabel("parsec");
//    plt::grid(true);

//    plt::show();

//    return 0;

