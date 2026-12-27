# Test module for src/pytheia/eigen_caster.h, built by ../test_eigen_caster.py.
cmake_minimum_required(VERSION 3.18)
project(eigen_caster_ext CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)
execute_process(COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
                OUTPUT_STRIP_TRAILING_WHITESPACE OUTPUT_VARIABLE nanobind_ROOT)
find_package(nanobind 3.1.0 EXACT CONFIG REQUIRED)

# The Eigen which the extension build fetched, else an installed one.
set(EIGEN_DIR "" CACHE PATH "folder containing Eigen/Core")
if(NOT EIGEN_DIR)
  find_package(Eigen3 REQUIRED CONFIG)
  get_target_property(EIGEN_DIR Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)
endif()

nanobind_add_module(eigen_caster_ext NB_STATIC NB_DOMAIN eigen_caster_ext
                    FREE_THREADED eigen_caster_ext.cc)
target_include_directories(eigen_caster_ext PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../src/pytheia" ${EIGEN_DIR})
