add_library(projective_icp SHARED
  pdp_solver.cpp
  points_utils.cpp
  pdp_aligner.cpp
  pdp_tracker.cpp
  pdp_projector.cpp
  config.cpp
  utils.cpp
  )

target_link_libraries(projective_icp
                      ${YAMLCPP_LIBRARY}
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
