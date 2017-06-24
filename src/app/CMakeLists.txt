include_directories(".")

add_executable(pdp_pure_tracking_app pdp_pure_tracking_app.cpp)
target_link_libraries(pdp_pure_tracking_app
  projective_icp
  ${OpenCV_LIBS}
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES}
 )

add_executable(pdp_convergence_test_app pdp_convergence_test_app.cpp cv_display_utils.cpp)
target_link_libraries(pdp_convergence_test_app
  projective_icp
  ${OpenCV_LIBS}
  ${catkin_LIBRARIES}
#  dvo_core
  ${Boost_LIBRARIES}
 )

add_executable(pdp_convergence_alternative pdp_convergence_alternative.cpp)
target_link_libraries(pdp_convergence_alternative
  projective_icp
  ${OpenCV_LIBS}
  ${catkin_LIBRARIES}
  ${Boost_LIBRARIES}
 )

