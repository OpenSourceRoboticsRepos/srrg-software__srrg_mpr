add_library(projective_icp SHARED
  config.cpp
  pyramid_calculator.cpp
  minimal_solver.cpp
  )

target_link_libraries(projective_icp
                      ${YAMLCPP_LIBRARY}
                      ${catkin_LIBRARIES}
                      ${OpenCV_LIBS})
