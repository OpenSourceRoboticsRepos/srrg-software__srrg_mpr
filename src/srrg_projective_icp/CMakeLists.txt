add_library(p3p SHARED
  pdp_solver.cpp
  points_utils.cpp
  pdp_aligner.cpp
  pdp_tracker.cpp
  pdp_projector.cpp
  config.cpp
  utils.cpp
  )

target_link_libraries(p3p
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
