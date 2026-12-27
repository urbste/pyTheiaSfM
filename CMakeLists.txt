# Copyright (C) 2013 The Regents of the University of California (Regents).
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are
# met:
#
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#
#     * Redistributions in binary form must reproduce the above
#       copyright notice, this list of conditions and the following
#       disclaimer in the documentation and/or other materials provided
#       with the distribution.
#
#     * Neither the name of The Regents or University of California nor the
#       names of its contributors may be used to endorse or promote products
#       derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Please contact the author of this library if you have any questions.
# Author: Chris Sweeney (sweeney.chris.m@gmail.com)

# nanobind (PYTHON_BUILD=ON) needs 3.15 or newer.
cmake_minimum_required(VERSION 3.15 FATAL_ERROR)

if(POLICY CMP0042)
  cmake_policy(SET CMP0042 NEW)
endif()
if(POLICY CMP0077)
  cmake_policy(SET CMP0077 NEW)
endif()

# Single source of truth with Python packaging (see root VERSION).
file(READ "${CMAKE_SOURCE_DIR}/VERSION" _theia_version_file)
string(STRIP "${_theia_version_file}" _theia_version_string)
# project() takes numbers only; VERSION may carry a suffix such as "rc1".
string(REGEX MATCH "^[0-9]+(\\.[0-9]+)*" _theia_version_string
  "${_theia_version_string}")
project(THEIA VERSION ${_theia_version_string} LANGUAGES C CXX)

include(GNUInstallDirs)

set(THEIA_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(THEIA_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(THEIA_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(THEIA_VERSION ${PROJECT_VERSION})

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ==============================================================================
# Additional cmake find modules
# ==============================================================================
list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")

option(BUILD_TESTING "Enable testing" OFF)
option(BUILD_DOCUMENTATION "Build html User's Guide" OFF)
option(PYTHON_BUILD "If we are building python bindings" OFF)
if (PYTHON_BUILD)
    add_definitions(-DPYTHON_BUILD)
endif()
# Native command line applications (src/apps: theia_global_sfm, theia_incremental_sfm,
# theia_hybrid_sfm, theia_info, theia_convert). Off by default and not part of the
# Python wheel build.
option(BUILD_APPS "Build the native command line applications in src/apps" OFF)

enable_testing()
if (NOT MSVC)
  add_definitions(-DGTEST_USE_OWN_TR1_TUPLE=1)
endif (NOT MSVC)
set(GTEST_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/libraries/gtest")
add_definitions(-DGTEST_TESTING_OUTPUT_DIRECTORY="${CMAKE_BINARY_DIR}/testing_output")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

set(CMAKE_RELEASE_POSTFIX "")
set(CMAKE_DEBUG_POSTFIX "-debug")

set(THEIA_ABI_VERSION ${PROJECT_VERSION})


#if (PYTHON_BUILD)
  # fPIC
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
#endif (PYTHON_BUILD)

# Eigen (5.0+ required; automatically fetched if not pre-installed)
set(MIN_EIGEN_VERSION 5.0)
option(THEIA_FETCH_EIGEN
  "Automatically download Eigen 5.0.1 headers if Eigen 5.0+ is not found" ON)
find_package(Eigen ${MIN_EIGEN_VERSION} QUIET)
if (NOT EIGEN_FOUND AND THEIA_FETCH_EIGEN)
  message(STATUS "Eigen >= ${MIN_EIGEN_VERSION} not found locally; fetching Eigen 5.0.1 headers...")
  include(FetchContent)
  FetchContent_Declare(
    eigen
    URL https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  FetchContent_GetProperties(eigen)
  if (NOT eigen_POPULATED)
    FetchContent_Populate(eigen)
  endif()
  set(EIGEN_INCLUDE_DIRS "${eigen_SOURCE_DIR}")
  set(EIGEN_VERSION "5.0.1")
  set(EIGEN_FOUND TRUE)
endif()
if (NOT EIGEN_FOUND)
  find_package(Eigen ${MIN_EIGEN_VERSION} REQUIRED)
endif()
message("-- Found Eigen version ${EIGEN_VERSION}: ${EIGEN_INCLUDE_DIRS}")

# Use a larger inlining threshold for Clang, since it hobbles Eigen,
# resulting in an unreasonably slow version of the blas routines. The
# -Qunused-arguments is needed because CMake passes the inline
# threshold to the linker and clang complains about it and dies.
set(BUILD_WITH_MARCH_NATIVE OFF CACHE BOOL "Enable architecture-aware optimization (-march=native)")
if(BUILD_WITH_MARCH_NATIVE)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -mtune=native -march=native")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -mtune=native -march=native")
    message(STATUS "Architecture-aware optimization (-march=native): ENABLED")
else()
    message(STATUS "Architecture-aware optimization (-march=native): DISABLED")
endif()

if (CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
  set(CMAKE_CXX_FLAGS
    "${CMAKE_CXX_FLAGS} -Qunused-arguments -mllvm -inline-threshold=600")
  # Older versions of Clang (<= 2.9) do not support the 'return-type-c-linkage'
  # option, so check for its presence before adding it to the default flags set.
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-Wno-return-type-c-linkage"
    HAVE_RETURN_TYPE_C_LINKAGE)
  if (HAVE_RETURN_TYPE_C_LINKAGE)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-return-type-c-linkage")
  endif(HAVE_RETURN_TYPE_C_LINKAGE)
endif ()

# Enable Link Time Optimization (LTO) for better performance.
# Skip for PYTHON_BUILD: LTO on libTHEIA.a linked into pytheia.so often produces
# undefined Eigen (and similar) template symbols at dlopen with GCC/Clang.
# "auto" starts one link job per core and ignores -j.
set(THEIA_LTO_JOBS "auto" CACHE STRING
  "Parallel jobs of GCC's link time optimization: a number or auto")
option(THEIA_WITH_LTO "Link time optimization, except for the Python bindings" ON)
if (THEIA_WITH_LTO AND NOT PYTHON_BUILD)
  if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -flto=${THEIA_LTO_JOBS}")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -flto=${THEIA_LTO_JOBS}")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -flto=${THEIA_LTO_JOBS}")
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -flto=${THEIA_LTO_JOBS}")
    set(CMAKE_MODULE_LINKER_FLAGS "${CMAKE_MODULE_LINKER_FLAGS} -flto=${THEIA_LTO_JOBS}")
    message(STATUS "Link Time Optimization (LTO): ENABLED with -flto=${THEIA_LTO_JOBS}")
  elseif (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /GL")
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} /GL")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} /LTCG")
    set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} /LTCG")
    set(CMAKE_MODULE_LINKER_FLAGS "${CMAKE_MODULE_LINKER_FLAGS} /LTCG")
    message(STATUS "Link Time Optimization (LTO): ENABLED with /GL for MSVC")
  else()
    message(STATUS "Link Time Optimization (LTO): NOT SUPPORTED for this compiler")
  endif()
else()
  message(STATUS "Link Time Optimization (LTO): DISABLED")
endif()

# Zero external compiled dependencies: only header-only Eigen, vendored
# header-only libraries, and Theia's built-in native logging + flag parser
# (libraries/miniglog/).
add_definitions(-DTHEIA_GFLAGS_NAMESPACE=google)
find_package(Threads REQUIRED)

# Treat Eigen headers as system headers so compiler warnings inside Eigen
# headers do not pollute build logs.

# build Third party libraries included in distro.
add_subdirectory(libraries)

# Eigen as global SYSTEM include (same as historic Theia): avoids embedding
# machine-specific paths in exported TheiaTargets. Consumers get Eigen via
# find_package in TheiaConfig.cmake.
include_directories(SYSTEM ${EIGEN_INCLUDE_DIRS})

include(OptimizeTheiaCompilerFlags)
optimizetheiacompilerflags()

add_subdirectory(src/theia)

if (BUILD_APPS)
  message(STATUS "Native applications (src/apps): ENABLED")
  add_subdirectory(src/apps)
endif (BUILD_APPS)

if (BUILD_DOCUMENTATION)
  message("-- Documentation building is enabled")

  # Generate the User's Guide (html).
  # The corresponding target is UserGuide, but is included in ALL.
  add_subdirectory(docs)
endif (BUILD_DOCUMENTATION)

# ---------------- Install commands ----------------- #
# Install the .h files
file(GLOB THEIA_HDRS ${CMAKE_SOURCE_DIR}/include/theia/*.h)
install(FILES ${THEIA_HDRS} DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/theia)

file(GLOB_RECURSE THEIA_INTERNAL_HDRS ${CMAKE_SOURCE_DIR}/src/theia/*.h)
install(DIRECTORY src/theia/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/theia
  FILES_MATCHING PATTERN "*.h")

install(DIRECTORY libraries/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/theia/libraries
  FILES_MATCHING PATTERN "*.h*")

# Add an uninstall target to remove all installed files.
configure_file("${CMAKE_SOURCE_DIR}/cmake/uninstall.cmake.in"
               "${CMAKE_BINARY_DIR}/cmake/uninstall.cmake"
               IMMEDIATE @ONLY)

add_custom_target(uninstall
                  COMMAND ${CMAKE_COMMAND} -P ${CMAKE_BINARY_DIR}/cmake/uninstall.cmake)

# Package config install directory (must be relative, not absolute).
if(WIN32)
  set(CMAKECONFIG_INSTALL_DIR CMake)
  set(RELATIVE_CMAKECONFIG_INSTALL_DIR CMake)
else()
  set(CMAKECONFIG_INSTALL_DIR ${CMAKE_INSTALL_DATAROOTDIR}/Theia)
  set(RELATIVE_CMAKECONFIG_INSTALL_DIR ${CMAKE_INSTALL_DATAROOTDIR}/Theia)
endif()

# This "exports" all targets which have been put into the export set
# "TheiaExport". This means that CMake generates a file with the given
# filename, which can later on be loaded by projects using this package.
# This file contains ADD_LIBRARY(bar IMPORTED) statements for each target
# in the export set, so when loaded later on CMake will create "imported"
# library targets from these, which can be used in many ways in the same way
# as a normal library target created via a normal ADD_LIBRARY().
install(EXPORT TheiaExport
        DESTINATION ${RELATIVE_CMAKECONFIG_INSTALL_DIR} FILE TheiaTargets.cmake)

# Figure out the relative path from the installed Config.cmake file to the
# install prefix (which may be at runtime different from the chosen
# CMAKE_INSTALL_PREFIX if under Windows the package was installed anywhere)
# This relative path will be configured into the TheiaConfig.cmake.
file(RELATIVE_PATH INSTALL_ROOT_REL_CONFIG_INSTALL_DIR
     ${CMAKE_INSTALL_PREFIX}/${CMAKECONFIG_INSTALL_DIR} ${CMAKE_INSTALL_PREFIX})

# Create a TheiaConfig.cmake file. <name>Config.cmake files are searched by
# FIND_PACKAGE() automatically. We configure that file so that we can put any
# information we want in it, e.g. version numbers, include directories, etc.
configure_file("${CMAKE_SOURCE_DIR}/cmake/TheiaConfig.cmake.in"
               "${CMAKE_CURRENT_BINARY_DIR}/TheiaConfig.cmake" @ONLY)

# Additionally, when CMake has found a TheiaConfig.cmake, it can check for a
# TheiaConfigVersion.cmake in the same directory when figuring out the version
# of the package when a version has been specified in the FIND_PACKAGE() call,
# e.g. FIND_PACKAGE(Theia [0.5.2] REQUIRED). The version argument is optional.
configure_file("${CMAKE_SOURCE_DIR}/cmake/TheiaConfigVersion.cmake.in"
               "${CMAKE_CURRENT_BINARY_DIR}/TheiaConfigVersion.cmake" @ONLY)

# Install these files into the same directory as the generated exports-file,
# we include the FindPackage scripts for libraries whose headers are included
# in the public API of Theia and should thus be present in THEIA_INCLUDE_DIRS.
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/TheiaConfig.cmake"
              "${CMAKE_CURRENT_BINARY_DIR}/TheiaConfigVersion.cmake"
              "${CMAKE_SOURCE_DIR}/cmake/FindEigen.cmake"
              DESTINATION ${CMAKECONFIG_INSTALL_DIR})


# python build
if (PYTHON_BUILD)
  # LTO on pytheia.so breaks Eigen across libTHEIA.a (undefined symbols at import
  # time). Force IPO/LTO off for the extension build tree.
  set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
  add_subdirectory(src/pytheia)
endif (PYTHON_BUILD)
