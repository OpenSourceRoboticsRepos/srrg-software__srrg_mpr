add_library(mpr_pyramid_lib SHARED
  mpr_pyramid.cpp
  mpr_pyramid_generator.cpp
  )

target_link_libraries(mpr_pyramid_lib
  mpr_utils_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  )
