add_library(mpr_types_lib SHARED
  parameters.cpp
  )

target_link_libraries(mpr_types_lib
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  )
