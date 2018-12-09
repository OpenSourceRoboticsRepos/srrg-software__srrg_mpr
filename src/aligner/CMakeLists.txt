add_library(mpr_aligner_lib SHARED
  mpr_solver.cpp
  mpr_aligner.cpp
  )

target_link_libraries(mpr_aligner_lib
  mpr_utils_lib
  mpr_pyramid_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  )
