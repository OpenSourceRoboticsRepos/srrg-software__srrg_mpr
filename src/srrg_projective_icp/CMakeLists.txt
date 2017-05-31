add_library(projective_icp SHARED
  pdp_solver.cpp
  pdp_aligner.cpp
  pdp_tracker.cpp
  pdp_projector.cpp
  config.cpp
  utils.cpp
  pyramid_calculator.cpp
  normal_computer.cpp
  cloud_sparsifier.cpp
  minimal_solver.cpp
  )

target_link_libraries(projective_icp
                      ${YAMLCPP_LIBRARY}
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
