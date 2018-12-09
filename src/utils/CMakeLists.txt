add_library(mpr_utils_lib SHARED
  mpr_utils.cpp
  mpr_stats.cpp
  )

target_link_libraries(mpr_utils_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  )
