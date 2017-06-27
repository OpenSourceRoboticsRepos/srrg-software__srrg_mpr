#include "pdp_stats.h"
namespace srrg_projective_icp {


  double PDPStats::timeProjections() const {
    double t=0;
    for (const_iterator it=begin(); it!=end(); ++it) {
      t+=it->time_projections;
    }
    return t;
  }


  double PDPStats::timeLinearize() const {
    double t=0;
    for (const_iterator it=begin(); it!=end(); ++it) {
      t+=it->time_linearize;
    }
    return t;
  }
 
}
