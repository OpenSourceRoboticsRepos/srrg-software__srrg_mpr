cmake_minimum_required(VERSION 2.8.3)
project(srrg_projective_icp)

#set the default path for built executables to the "bin" directory
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)
#set the default path for built libraries to the "lib" directory
set(LIBRARY_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/lib)

# To uncomment in the futute
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --std=c++11 -g -fPIC")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --std=c++11  -march=native")

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/cmake_modules)
set(CMAKE_BUILD_TYPE Release)

message(STATUS CMAKE_MODULE_PATH = ${CMAKE_MODULE_PATH})

message(STATUS "PROCESSOR_TYPE: [${CMAKE_HOST_SYSTEM_PROCESSOR}]")
if (${CMAKE_HOST_SYSTEM_PROCESSOR} MATCHES armv7l)
  set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -march=armv7-a -mfpu=neon-vfpv4 -mfloat-abi=hard -funsafe-math-optimizations")
  set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=armv7-a -mfpu=neon-vfpv4 -mfloat-abi=hard -funsafe-math-optimizations")
  message("ENABLING ARM NEON OPTIMIZATIONS")
endif ()



## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  srrg_core
  srrg_core_viewers
  srrg_core_map_gui
  srrg_gl_helpers
  srrg_nicp
  srrg_nicp_tracker
  srrg_nicp_tracker_gui
#  dvo_core
  )

 # find_package(dvo_core QUIET)
 # if(dvo_core_FOUND)
 #   message(STATUS "dvo_core FOUND ${dvo_core_DIR}")
 #   add_definitions(-DSRRG_DVO_COMPARISON=1)
 #   set(SRRG_PROJECTIVE_ICP_USE_DVO true)
 # endif()

## System dependencies are found with CMake's conventions
find_package(Boost REQUIRED COMPONENTS system)
# Find Eigen3
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

find_package(OpenCV REQUIRED)
message(STATUS "using OpenCV version ${OpenCV_VERSION} (${OpenCV_DIR})")
include_directories(${OpenCV_INCLUDE_DIRS})
message(STATUS "OpenCV_INCLUDE_DIRS: ${OpenCV_INCLUDE_DIRS}")

# Find OpenGL
find_package(OpenGL REQUIRED)
include_directories(${OPENGL_INCLUDE})

# Find QGLViewer
find_package(QGLViewer REQUIRED)
include_directories(${QGLVIEWER_INCLUDE_DIR})

find_package(YamlCpp REQUIRED)
message(STATUS YAMLCPP_INCLUDE_DIR = ${YAMLCPP_INCLUDE_DIR})
message(STATUS YAMLCPP_LIBRARY = ${YAMLCPP_LIBRARY})
include_directories(${YAMLCPP_INCLUDE_DIR})

#bdc from ds: check if qt5 is available - lock variable to false if qt4 should be used
set(SRRG_PROJECTIVE_ICP_USE_QT_5 false)
find_package(Qt5Widgets)
if(${Qt5Widgets_FOUND})

  #ds only enable qt5 if ros kinetic is present
  if("$ENV{ROS_DISTRO}" STREQUAL "kinetic")
    set(SRRG_PROJECTIVE_ICP_USE_QT_5 true)
  endif()
endif()

#ds depending on found qt installation
if(${SRRG_PROJECTIVE_ICP_USE_QT_5})
  message("using Qt 5")
  find_package(Qt5 COMPONENTS Xml OpenGL Widgets REQUIRED)
else()
  message("using Qt 4")
  find_package(Qt4 REQUIRED)
endif()

#bdc from ds: specific includes: qt, switch to modern era
if(${SRRG_PROJECTIVE_ICP_USE_QT_5})
  include_directories(${Qt5Xml_INCLUDE_DIRS} ${Qt5OpenGL_INCLUDE_DIRS} ${Qt5Widgets_INCLUDE_DIRS})
else()
  include_directories(${QT_INCLUDES})
endif()

# add some useful constants to configuration
configure_file(config/config.h.in ${PROJECT_SOURCE_DIR}/config/config.h)


find_package(PythonLibs 2.7)
#target_include_directories(srrg_projective_icp PRIVATE ${PYTHON_INCLUDE_DIRS})

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if you package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
#if(${SRRG_PROJECTIVE_ICP_USE_DVO})
#  message("setting catkin_depends with DVO")
  catkin_package(
    INCLUDE_DIRS src
    LIBRARIES projective_icp
    CATKIN_DEPENDS srrg_core srrg_core_viewers srrg_core_map_gui srrg_gl_helpers srrg_nicp srrg_nicp_tracker srrg_nicp_tracker_gui #dvo_core
    #  DEPENDS system_lib
    )
# else()
#   message("setting catkin_depends without DVO")
#   catkin_package(
#     INCLUDE_DIRS src
#     LIBRARIES projective_icp
#     CATKIN_DEPENDS srrg_core srrg_core_viewers srrg_core_map_gui srrg_gl_helpers srrg_nicp srrg_nicp_tracker srrg_nicp_tracker_gui
#     #  DEPENDS system_lib
#     )
# endif()

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
# include_directories(include)
include_directories(
  src
  ${PROJECT_SOURCE_DIR}
  ${catkin_INCLUDE_DIRS}
  ${PYTHON_INCLUDE_DIRS}
)

add_subdirectory(${PROJECT_SOURCE_DIR}/src)

#add_subdirectory(${PROJECT_SOURCE_DIR}/test)

