#include "srrg_projective_icp/pdp_stats.h"
#include "srrg_boss/deserializer.h"
#include "srrg_boss/serializable.h"

using namespace std;
using namespace srrg_projective_icp;
using namespace srrg_boss;

const char* banner[] = {
    "\n\nUsage:   "
    "\n",
    "Example:   ", "Options:\n", "------------------------------------------\n",
    "pdp_log_loader  <string>   depth image topic name, as in the txtio file",
    "-h                          this help\n", 0};


int main(int argc, char** argv) {
  std::vector<PDPStats*> total_stats;
  Deserializer des;
  des.setFilePath(argv[1]);
  while ( Serializable* o=des.readObject() ){
      total_stats.push_back(dynamic_cast<PDPStats*>(o));
  }
  cerr << "loaded " << total_stats.size() << " elements" << endl;
  return 0;
}
