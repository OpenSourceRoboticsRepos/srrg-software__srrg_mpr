#include "srrg_projective_icp/test_tools/testing_farm.h"

void TestingFarm::ProcessKeyPressed(char key_pressed) {
  float increment = 0.01f;
  switch (key_pressed) {
    case '-': increment = -increment;
    case '+':
      if (_active_param_idx < 0) { break; }
      _guess_t(_active_param_idx) += increment;
      _guess_T = srrg_core::v2t(_guess_t);
      break;
    case '0':
    case '1':
    case '2':
    case '3':
    case '4':
    case '5':
      _active_param_idx = key_pressed - '0';
      fprintf(stderr, "T(%d) selected as active\n", _active_param_idx);
      break;
    case 's':
      _scale += 1;
      fprintf(stderr, "scale is now %d\n", _scale);
      break;
    case 'a':
      _scale -= 1;
      fprintf(stderr, "scale is now %d\n", _scale);
      break;
  }
}


TestingFarm::TestingFarm(float min_depth, float max_depth) {
  _full_solver.setMinMaxDepth(min_depth, max_depth);
  _full_solver.setDamping(1);
  _full_solver.setChannelErrorGeneration();
  _full_solver.setOmegas(1.f, 1.f, 1.f);

  _id_solver.setMinMaxDepth(min_depth, max_depth);
  _id_solver.setDamping(1);
  _id_solver.setChannelErrorGeneration();
  _id_solver.setOmegas(1.f, 1.f, 0.f);

  _dn_solver.setMinMaxDepth(min_depth, max_depth);
  _dn_solver.setDamping(1);
  _dn_solver.setChannelErrorGeneration();
  _dn_solver.setOmegas(0.f, 1.f, 1.f);
}
