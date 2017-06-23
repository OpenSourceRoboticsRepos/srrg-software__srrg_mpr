include_directories(".")

# add_executable(pdp_real_test pdp_real_test.cpp)
# target_link_libraries(pdp_real_test
#   projective_icp
#   ${OpenCV_LIBS}
#   ${OPENGL_gl_LIBRARY}
#   ${OPENGL_glu_LIBRARY}
#   ${QGLVIEWER_LIBRARY}
#   ${catkin_LIBRARIES}
#   ${Boost_LIBRARIES}
#  )

# add_executable(pdp_TUM_test pdp_TUM_test.cpp)
# target_link_libraries(pdp_TUM_test
#   projective_icp
#   ${OpenCV_LIBS}
#   ${OPENGL_gl_LIBRARY}
#   ${OPENGL_glu_LIBRARY}
#   ${QGLVIEWER_LIBRARY}
#   ${catkin_LIBRARIES}
#   ${YAMLCPP_LIBRARY}
#   ${Boost_LIBRARIES}
#  )

# add_executable(pdp_perf_test pdp_perf_test.cpp)
# target_link_libraries(pdp_perf_test
#   projective_icp
#   ${OpenCV_LIBS}
#   ${catkin_LIBRARIES}
#   ${Boost_LIBRARIES}
#   )

# add_executable(pdp_tracker_gui_app pdp_tracker_gui_app.cpp)
# target_link_libraries(pdp_tracker_gui_app
#   projective_icp
#   ${OpenCV_LIBS}
#   ${OPENGL_gl_LIBRARY}
#   ${OPENGL_glu_LIBRARY}
#   ${QGLVIEWER_LIBRARY}
#   ${catkin_LIBRARIES}
#   ${YAMLCPP_LIBRARY}
#   ${Boost_LIBRARIES}
#  )

# add_executable(pdp_refuck_app pdp_refac_test.cpp)
# target_link_libraries(pdp_refuck_app
#   projective_icp
#   ${OpenCV_LIBS}
#   ${OPENGL_gl_LIBRARY}
#   ${OPENGL_glu_LIBRARY}
#   ${QGLVIEWER_LIBRARY}
#   ${catkin_LIBRARIES}
#   ${YAMLCPP_LIBRARY}
#   ${Boost_LIBRARIES}
#  )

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

# add_executable(pdp_convergence_alternative pdp_convergence_alternative.cpp)
# target_link_libraries(pdp_convergence_alternative
#   projective_icp
#   ${OpenCV_LIBS}
#   ${catkin_LIBRARIES}
#   ${Boost_LIBRARIES}
#  )

# if(${SRRG_PROJECTIVE_ICP_USE_DVO})
#   message("targeting dvo in pdp_convergence_app")
#   target_link_libraries(pdp_convergence_test_app
#     dvo_core
#     )
# endif()


if(${SRRG_PROJECTIVE_ICP_USE_QT_5})
  set(PROJECTIVE_ICP_QT_LIBS
      Qt5::Core
      Qt5::Widgets
      Qt5::OpenGL
      Qt5::Xml)
else()
  set(PROJECTIVE_ICP_QT_LIBS
      ${QT_QTCORE_LIBRARY}
      ${QT_QTGUI_LIBRARY}
      ${QT_QTXML_LIBRARY}
      ${QT_QTOPENGL_LIBRARY})
endif()

#target_link_libraries(pdp_real_test ${PROJECTIVE_ICP_QT_LIBS})
#target_link_libraries(pdp_tracker_gui_app ${PROJECTIVE_ICP_QT_LIBS})
#target_link_libraries(pdp_TUM_test ${PROJECTIVE_ICP_QT_LIBS})

# target_link_libraries(pdp_tracker_test ${PROJECTIVE_ICP_QT_LIBS})

