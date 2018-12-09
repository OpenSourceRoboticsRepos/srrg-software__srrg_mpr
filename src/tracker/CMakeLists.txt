add_library(mpr_tracker_lib SHARED
  mpr_tracker.cpp
  )

target_link_libraries(mpr_tracker_lib
  mpr_pyramid_lib
  mpr_utils_lib
  mpr_aligner_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  )
