add_executable(pdp_solver_test pdp_solver_test.cpp)

target_link_libraries(pdp_solver_test
  p3p
  ${OpenCV_LIBS}
)


add_executable(pdp_real_test pdp_real_test.cpp)

target_link_libraries(pdp_real_test
 p3p
 ${OpenCV_LIBS}
)
