# add_executable(pdp_solver_test pdp_solver_test.cpp)
# target_link_libraries(pdp_solver_test
#   p3p
#   ${OpenCV_LIBS}
#   ${catkin_LIBRARIES}
# )

include_directories(".")

add_executable(pdp_real_test pdp_real_test.cpp)
target_link_libraries(pdp_real_test
  p3p
  ${OpenCV_LIBS}
  ${OPENGL_gl_LIBRARY}
  ${OPENGL_glu_LIBRARY}
  ${QGLVIEWER_LIBRARY}
  ${catkin_LIBRARIES}
 )

add_executable(pdp_TUM_test pdp_TUM_test.cpp)
target_link_libraries(pdp_TUM_test
  p3p
  ${OpenCV_LIBS}
  ${OPENGL_gl_LIBRARY}
  ${OPENGL_glu_LIBRARY}
  ${QGLVIEWER_LIBRARY}
  ${catkin_LIBRARIES}
 )

add_executable(pdp_perf_test pdp_perf_test.cpp)
target_link_libraries(pdp_perf_test
  p3p
  ${OpenCV_LIBS}
  ${catkin_LIBRARIES}
  )

add_executable(pdp_tracker_gui_app pdp_tracker_gui_app.cpp)
target_link_libraries(pdp_tracker_gui_app
  p3p
  ${OpenCV_LIBS}
  ${OPENGL_gl_LIBRARY}
  ${OPENGL_glu_LIBRARY}
  ${QGLVIEWER_LIBRARY}
  ${catkin_LIBRARIES}
 )

# add_executable(pdp_tracker_test pdp_tracker_test.cpp)
# target_link_libraries(pdp_tracker_test
#   p3p
#   ${OpenCV_LIBS}
#   ${OPENGL_gl_LIBRARY}
#   ${OPENGL_glu_LIBRARY}
#   ${QGLVIEWER_LIBRARY}
#   ${catkin_LIBRARIES}
#   pthread
#  )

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

target_link_libraries(pdp_real_test ${PROJECTIVE_ICP_QT_LIBS})
target_link_libraries(pdp_tracker_gui_app ${PROJECTIVE_ICP_QT_LIBS})
target_link_libraries(pdp_TUM_test ${PROJECTIVE_ICP_QT_LIBS})

# target_link_libraries(pdp_tracker_test ${PROJECTIVE_ICP_QT_LIBS})

