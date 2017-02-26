add_executable(pdp_solver_test pdp_solver_test.cpp)
target_link_libraries(pdp_solver_test
  p3p
  ${OpenCV_LIBS}
  ${catkin_LIBRARIES}
)

add_executable(pdp_real_test pdp_real_test.cpp)
target_link_libraries(pdp_real_test
  p3p
  #srrg_core_viewers_library
  srrg_core_map_viewers_library
  srrg_nicp_library
  ${OpenCV_LIBS}
  ${OPENGL_gl_LIBRARY} 
  ${OPENGL_glu_LIBRARY}
  ${QGLVIEWER_LIBRARY} 
  ${catkin_LIBRARIES}
 )

#bdc from ds: package specific linkage: qt
if(${SRRG_PROJECTIVE_ICP_USE_QT_5})
  target_link_libraries(pdp_real_test
    Qt5::Widgets
    Qt5::OpenGL
    )
else()
  target_link_libraries(pdp_real_test
    ${QT_QTCORE_LIBRARY}
    ${QT_QTGUI_LIBRARY}
    ${QT_QTXML_LIBRARY}
    ${QT_QTOPENGL_LIBRARY}
  )
endif()


