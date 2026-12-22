
set(PACKAGE_NAME pytheia)

set(PY_ALL_SOURCE_FILES
    module.cc
    matching/matching.cc
    math/math.cc
    mvs/mvs.cc
    solvers/solvers.cc
    sfm/sfm.cc
    sfm/camera_models.cc
    sfm/camera.cc
    sfm/pose.cc
    sfm/transformation.cc
    sfm/ransac_estimators.cc
    sfm/triangulation.cc
    sfm/two_view.cc
    sfm/view_graph.cc
    sfm/view_track.cc
    sfm/reconstruction.cc
    sfm/bundle_adjustment.cc
    sfm/position_estimation.cc
    sfm/rotation_estimation.cc
    sfm/reconstruction_estimator_options.cc
    sfm/reconstruction_estimator.cc
    sfm/init_free_options.cc
    sfm/init_free.cc
    io/io.cc)

set(PY_ALL_HEADER_FILES
    bindings.h
    casters.h
    eigen_caster.h
    enum_casters.h
    matching/matching.h
    math/math.h
    mvs/mvs.h
    solvers/solvers.h
    sfm/sfm.h
    io/io.h)


# nanobind is a pip build requirement: ask the interpreter for its CMake files.
find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)
execute_process(
  COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
  OUTPUT_VARIABLE nanobind_ROOT
  OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE _nanobind_result)
if (NOT _nanobind_result EQUAL 0)
  message(FATAL_ERROR "nanobind is not installed for ${Python_EXECUTABLE} "
    "(pip install nanobind==3.1.0).")
endif()
find_package(nanobind 3.1.0 EXACT CONFIG REQUIRED)

# FREE_THREADED is ignored by interpreters with a GIL. NOMINSIZE keeps -O3: the
# Eigen templates instantiated here may also be the ones libTHEIA ends up with.
nanobind_add_module(${PACKAGE_NAME}
    NB_STATIC NB_DOMAIN pytheia FREE_THREADED NOMINSIZE
    ${PY_ALL_HEADER_FILES} ${PY_ALL_SOURCE_FILES})

# Same build-tree paths as libTHEIA (PRIVATE there, so they do not propagate).
target_include_directories(${PACKAGE_NAME} BEFORE PRIVATE
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/libraries/miniglog>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/src>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/libraries>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/libraries/spectra>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/libraries/Sophus>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/libraries/cereal/include>
  $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/libraries/stlplus3>
)

target_link_libraries(${PACKAGE_NAME} PRIVATE ${CMAKE_PROJECT_NAME})
if (WIN32)
    target_link_options(${PACKAGE_NAME} PUBLIC "/force:multiple")
endif()

# Type stubs. nanobind's stubgen imports the built extension, so this needs an
# interpreter which can run it (switch off when cross compiling). The stubs end
# up in lib/stubs/pytheia/pytheia/ and are copied next to the extension.
option(PYTHEIA_GENERATE_STUBS "Generate the .pyi stubs of the extension" ON)
if(PYTHEIA_GENERATE_STUBS)
  # A stand-in for the package which holds nothing but the extension, so that
  # it is imported under its real name without the Python sources around it.
  set(_stage "${CMAKE_BINARY_DIR}/lib/stubs/stage")
  file(GENERATE OUTPUT "${_stage}/pytheia/__init__.py" CONTENT "")
  set(_stub_dir "${CMAKE_BINARY_DIR}/lib/stubs/pytheia")
  set(_stubs
      __init__.pyi io.pyi matching.pyi math/__init__.pyi math/Sophus.pyi
      mvs.pyi sfm.pyi solvers.pyi)
  list(TRANSFORM _stubs PREPEND "${_stub_dir}/pytheia/")

  add_custom_command(TARGET ${PACKAGE_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:${PACKAGE_NAME}>
            "${_stage}/pytheia/$<TARGET_FILE_NAME:${PACKAGE_NAME}>"
    VERBATIM)

  nanobind_add_stub(${PACKAGE_NAME}_stub
    MODULE pytheia.pytheia
    RECURSIVE
    OUTPUT_PATH "${_stub_dir}"
    OUTPUT ${_stubs}
    PATTERN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/stubs.pat"
    PYTHON_PATH "${_stage}"
    DEPENDS ${PACKAGE_NAME})
endif()

# Use `make pip-package` to create the pip package in the build directory
# add_custom_target(pip-package
#     COMMAND ${PYTHON_EXECUTABLE} setup.py bdist_wheel --dist-dir pip_package
#     COMMAND echo "pip wheel created at ${PYTHON_PACKAGE_DST_DIR}/pip_package"
#     WORKING_DIRECTORY ${PYTHON_PACKAGE_DST_DIR}
#     DEPENDS python-package
# )