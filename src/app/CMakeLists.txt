include_directories(".")

add_executable(pdp_tracker_app pdp_tracker_app.cpp)
target_link_libraries(pdp_tracker_app
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(pdp_convergence_test_app pdp_convergence_test_app.cpp)
target_link_libraries(pdp_convergence_test_app
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(pdp_convergence_spherical_app pdp_convergence_spherical_app.cpp)
target_link_libraries(pdp_convergence_spherical_app
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(pdp_convergence_velodyne_app pdp_convergence_velodyne_app.cpp)
target_link_libraries(pdp_convergence_velodyne_app
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )


add_executable(pdp_aligner_test pdp_aligner_test.cpp)
target_link_libraries(pdp_aligner_test
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )


add_executable(pdp_log_loader_test pdp_log_loader.cpp)
target_link_libraries(pdp_log_loader_test
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )



add_executable(pdp_velodyne_loader pdp_velodyne_loader.cpp)
target_link_libraries(pdp_velodyne_loader
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )
