include_directories(".")

add_executable(mpr_tracker_app mpr_tracker_app.cpp)
target_link_libraries(mpr_tracker_app
  mpr
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(mpr_convergence_test_app mpr_convergence_test_app.cpp)
target_link_libraries(mpr_convergence_test_app
  mpr
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(mpr_convergence_spherical_app mpr_convergence_spherical_app.cpp)
target_link_libraries(mpr_convergence_spherical_app
  mpr
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(mpr_convergence_velodyne_app mpr_convergence_velodyne_app.cpp)
target_link_libraries(mpr_convergence_velodyne_app
  mpr
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(mpr_aligner_test mpr_aligner_test.cpp)
target_link_libraries(mpr_aligner_test
  mpr
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(mpr_log_loader_test mpr_log_loader.cpp)
target_link_libraries(mpr_log_loader_test
  mpr
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(mpr_velodyne_loader mpr_velodyne_loader.cpp)
target_link_libraries(mpr_velodyne_loader
  mpr
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )
