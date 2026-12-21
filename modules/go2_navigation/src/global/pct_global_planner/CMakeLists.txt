# SPDX-License-Identifier: GPL-2.0-or-later
# 2026-12-19: Document the SDK cross-build support for the native Python module.
# 2026-12-21: SpacemiT added the pybind11 license for the installed native extension.
# 2026-12-21: SpacemiT added the saved-map navigation coordinator.
cmake_minimum_required(VERSION 3.16)
project(pct_global_planner)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED)

set(pct_sources
    src/native_bindings.cpp
    vendor/pct/a_star/a_star_search.cc
    vendor/pct/map_manager/dense_elevation_map.cc)
if(CMAKE_CROSSCOMPILING)
    # The host Python runs ament. Only the target interpreter may load this module.
    set(PCT_PYTHON_INCLUDE_DIR "" CACHE PATH "Directory containing target Python.h")
    set(PCT_PYBIND11_INCLUDE_DIR "" CACHE PATH "Directory containing pybind11/pybind11.h")
    if(NOT EXISTS "${PCT_PYTHON_INCLUDE_DIR}/Python.h" OR
       NOT EXISTS "${PCT_PYBIND11_INCLUDE_DIR}/pybind11/pybind11.h" OR
       NOT PYTHON_INSTALL_DIR)
        message(FATAL_ERROR "Set PCT_PYTHON_INCLUDE_DIR, PCT_PYBIND11_INCLUDE_DIR and "
            "PYTHON_INSTALL_DIR for the target Python environment")
    endif()
    ament_python_install_package(${PROJECT_NAME} SKIP_COMPILE)
    add_library(_native MODULE ${pct_sources})
    set_target_properties(_native PROPERTIES PREFIX "" CXX_VISIBILITY_PRESET hidden)
    target_include_directories(_native SYSTEM PRIVATE "${PCT_PYTHON_INCLUDE_DIR}")
    # A sysroot's usr/include must follow the toolchain's C++ standard library.
    target_compile_options(_native PRIVATE "-idirafter${PCT_PYBIND11_INCLUDE_DIR}")
else()
    find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
    find_package(pybind11 REQUIRED)
    ament_python_install_package(${PROJECT_NAME})
    pybind11_add_module(_native ${pct_sources})
endif()
target_compile_features(_native PRIVATE cxx_std_17)
target_include_directories(_native PRIVATE vendor/pct)
target_link_libraries(_native PRIVATE Eigen3::Eigen)
install(TARGETS _native LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME})

# The UAV coordinator uses the existing TomogramPlanner and the same target Python ABI.
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
add_executable(navigation_global_route src/navigation_global_route.cpp)
target_compile_features(navigation_global_route PRIVATE cxx_std_17)
ament_target_dependencies(navigation_global_route PUBLIC rclcpp geometry_msgs nav_msgs std_msgs)
target_link_libraries(navigation_global_route PRIVATE Eigen3::Eigen)
if(CMAKE_CROSSCOMPILING)
    get_filename_component(python_abi "${PCT_PYTHON_INCLUDE_DIR}" NAME)
    find_library(PCT_PYTHON_LIBRARY NAMES "${python_abi}")
    if(NOT PCT_PYTHON_LIBRARY)
        message(FATAL_ERROR "Install the target Python development library for ${python_abi}")
    endif()
    target_include_directories(navigation_global_route SYSTEM PRIVATE "${PCT_PYTHON_INCLUDE_DIR}")
    target_compile_options(navigation_global_route PRIVATE "-idirafter${PCT_PYBIND11_INCLUDE_DIR}")
    target_link_libraries(navigation_global_route PRIVATE "${PCT_PYTHON_LIBRARY}")
else()
    target_link_libraries(navigation_global_route PRIVATE pybind11::embed)
endif()
install(TARGETS navigation_global_route DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS src/pct_global_planner_node.py DESTINATION lib/${PROJECT_NAME}
  RENAME pct_global_planner_node)
install(PROGRAMS src/pct_generate_tomogram.py DESTINATION lib/${PROJECT_NAME}
  RENAME pct_generate_tomogram)
install(FILES LICENSE NOTICE pybind11_bsd.txt DESTINATION share/${PROJECT_NAME})
install(FILES vendor/pct/NOTICE DESTINATION share/${PROJECT_NAME}/vendor/pct)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_tomogram test/test_tomogram.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/test_python)
  ament_add_pytest_test(test_cpu_tomography test/test_cpu_tomography.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/test_python)
  ament_add_pytest_test(test_binary_traversability test/test_binary_traversability.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/test_python)
  ament_add_pytest_test(test_path_smoothing test/test_path_smoothing.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/test_python)
  # The source package and its native extension must be importable together.
  file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/test_python)
  file(COPY ${CMAKE_CURRENT_SOURCE_DIR}/${PROJECT_NAME}
    DESTINATION ${CMAKE_CURRENT_BINARY_DIR}/test_python
    PATTERN "__pycache__" EXCLUDE)
  add_custom_command(TARGET _native POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:_native>
      ${CMAKE_CURRENT_BINARY_DIR}/test_python/${PROJECT_NAME}/$<TARGET_FILE_NAME:_native>)
endif()

ament_package()
