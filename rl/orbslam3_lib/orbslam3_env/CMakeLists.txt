cmake_minimum_required(VERSION 3.18)
project(orbslam3_env)

# Required for static libraries linked into pybind11 shared modules (.so)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Set PYTHONPATH by modifying the environment
set(ENV{PYTHONPATH} "/usr/bin/python3:$ENV{PYTHONPATH}")
find_package(OpenCV 4.2)
   if(NOT OpenCV_FOUND)
      message(FATAL_ERROR "OpenCV > 4.2 not found.")
   endif()
find_package(Boost REQUIRED COMPONENTS filesystem)
find_package(Eigen3 3.1.0 REQUIRED)

# ORB_SLAM3 core library (pre-built in container at /root/ORB_SLAM3-dev)
set(ORB_SLAM3_ROOT "$ENV{ORB_SLAM3_DIR}" CACHE PATH "ORB-SLAM3 source directory")
if(NOT ORB_SLAM3_ROOT)
    get_filename_component(ORB_SLAM3_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../thirdparty/ORB_SLAM3" ABSOLUTE)
endif()
find_library(ORB_SLAM3_LIB NAMES ORB_SLAM3 PATHS "${ORB_SLAM3_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# Pangolin: find the same CMake config used when building ORB_SLAM3 so that
# the correct GL/GLEW include dirs are inherited (avoids undeclared GL symbols
# in pangolin/gl/gl.hpp and pangolin/gl/glsl.hpp).
find_package(Pangolin REQUIRED)

include_directories(
    ${ORB_SLAM3_ROOT}
    ${ORB_SLAM3_ROOT}/include
    ${ORB_SLAM3_ROOT}/include/CameraModels
    ${ORB_SLAM3_ROOT}/Thirdparty/Sophus
    ${ORB_SLAM3_ROOT}/Thirdparty/DBoW2
    ${ORB_SLAM3_ROOT}/Thirdparty/g2o
    ${Pangolin_INCLUDE_DIRS}
    include
)

find_package(pybind11 CONFIG REQUIRED)
include_directories(${PYTHON_INCLUDE_DIRS})

set(HEADERS
  include/orbslam3_env/orbslam3_env.h
)

set(SOURCES
  src/orbslam3_env.cpp
  src/orbslam3_vec_env.cpp
)

# Interface Library
add_library(${PROJECT_NAME}_lib
  src/orbslam3_vec_env.cpp
  src/orbslam3_env.cpp
)

# orbslam3_env.cpp includes System.h → Viewer.h → Pangolin GL headers.
# Those GL headers require compile definitions (e.g. HAVE_GLEW or HAVE_EPOXY)
# that tell Pangolin which GL extension loader to use.  include_directories()
# alone does NOT propagate these definitions; they live on the Pangolin::Pangolin
# CMake target as INTERFACE_COMPILE_DEFINITIONS.  Extract and apply them here
# without actually linking Pangolin (linking causes a pybind11 double-init crash
# because Pangolin embeds its own Python bindings in libpangolin.so).
if(TARGET Pangolin::Pangolin)
    get_target_property(_pangolin_defs Pangolin::Pangolin INTERFACE_COMPILE_DEFINITIONS)
    if(_pangolin_defs)
        target_compile_definitions(${PROJECT_NAME}_lib PRIVATE ${_pangolin_defs})
    endif()
endif()

# GLEW fallback: if Pangolin carries no interface defs, find GLEW directly.
# GLEW provides the GL extension function declarations needed by Pangolin GL headers.
find_package(GLEW QUIET)
if(GLEW_FOUND)
    target_compile_definitions(${PROJECT_NAME}_lib PRIVATE HAVE_GLEW=1)
    target_include_directories(${PROJECT_NAME}_lib PRIVATE ${GLEW_INCLUDE_DIRS})
endif()

target_link_libraries(${PROJECT_NAME}_lib
  PUBLIC
  ${ORB_SLAM3_LIB}
  # Pangolin is intentionally NOT linked here: its symbols are already embedded
  # in libORB_SLAM3.so, and linking ${Pangolin_LIBRARIES} directly causes a
  # pybind11 double-init crash when Pangolin ships its own Python bindings.
  ${OpenCV_LIBS}
  Eigen3::Eigen
  Boost::filesystem
)

# Pybind module: only pybind_wrapper.cpp — do NOT include ${SOURCES} here.
# pybind_wrapper.cpp → orbslam3_vec_env.h → orbslam3_env.h forward-declares
# ORB_SLAM3::System, so it never pulls in System.h → Pangolin GL headers.
# Including ${SOURCES} in the pybind target would re-compile orbslam3_env.cpp
# (with System.h) inside the pybind module compilation, causing the same GL errors.
pybind11_add_module(${PROJECT_NAME} MODULE src/pybind_wrapper.cpp)
target_link_libraries(${PROJECT_NAME}
  PRIVATE
  ${PROJECT_NAME}_lib
)
