#pragma once

#include "Eigen/Core"
#include "Eigen/Geometry"

#include "srrg_projective_icp/pyramid_calculator.h"
#include "srrg_projective_icp/cloud_sparsifier.h"
#include "srrg_projective_icp/minimal_solver.h"

namespace sr = srrg_projective_icp;

class TestingFarm {
 public:
  TestingFarm(float min_depth, float max_depth);

  void ProcessKeyPressed(char key_pressed);

private:
  Eigen::Isometry3f _guess_T = Eigen::Isometry3f::Identity();
  srrg_core::Vector6f _guess_t = srrg_core::Vector6f::Zero();

  sr::PyramidCalculator _pyramid_calculator;
  sr::CloudSparsifier _cloud_sparsifier;

  sr::MinimalSolver _full_solver;
  sr::MinimalSolver _id_solver;
  sr::MinimalSolver _dn_solver;

  int _scale = -1;
  int _active_param_idx = -1;

};
