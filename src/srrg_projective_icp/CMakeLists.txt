add_library(projective_icp SHARED
  pyramid_calculator.cpp
  pdp_utils.cpp
  pdp_solver.cpp
  )

target_link_libraries(projective_icp
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
