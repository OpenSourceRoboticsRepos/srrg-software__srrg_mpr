add_library(projective_icp SHARED
  pdp_utils.cpp
  pdp_stats.cpp
  pdp_pyramid.cpp
  pdp_pyramid_generator.cpp
  pdp_solver.cpp
  pdp_aligner.cpp
  pdp_tracker.cpp
  )

target_link_libraries(projective_icp
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
