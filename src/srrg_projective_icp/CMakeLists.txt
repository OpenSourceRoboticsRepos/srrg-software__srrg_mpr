add_library(projective_icp SHARED
  pdp_utils.cpp
  pdp_pyramid.cpp
  pdp_pyramid_generator.cpp
  pdp_solver.cpp
  )

target_link_libraries(projective_icp
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
