add_library(p3p SHARED
  p3p_camera.h p3p_camera.cpp
  pdp_solver.h pdp_solver.cpp
  points_utils.h points_utils.cpp
  pdp_defs.h
  utils.h  utils.cpp
  )

target_link_libraries(p3p
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
