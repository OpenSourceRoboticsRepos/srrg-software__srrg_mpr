include_directories(".")

add_executable(pdp_pure_tracking_app pdp_pure_tracking_app.cpp)
target_link_libraries(pdp_pure_tracking_app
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

add_executable(pdp_tracker_test pdp_tracker_test.cpp)
target_link_libraries(pdp_tracker_test
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )

add_executable(pdp_tracker_test_spherical pdp_tracker_test_spherical.cpp)
target_link_libraries(pdp_tracker_test_spherical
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


# add_executable(pdp_convergence_alternative pdp_convergence_alternative.cpp)
# target_link_libraries(pdp_convergence_alternative
#   projective_icp
#   ${OpenCV_LIBS}
#   ${catkin_LIBRARIES}
#   ${Boost_LIBRARIES}
#  )


# add_executable(pdp_plot_test pdp_plot_test.cpp)
# target_link_libraries(pdp_plot_test
#   projective_icp
#   ${PYTHON_LIBRARIES}
#   ${OpenCV_LIBS}
#   ${Boost_LIBRARIES}
#   ${catkin_LIBRARIES}
#  )

add_executable(pdp_velodyne_loader pdp_velodyne_loader.cpp)
target_link_libraries(pdp_velodyne_loader
  projective_icp
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
 )
