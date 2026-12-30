cmake_minimum_required(VERSION 3.16)
project(vio)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(mpp_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(common REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

include("${CMAKE_CURRENT_LIST_DIR}/../../cmake/robot_sdk.cmake")
spacemit_find_mpp()
find_package(spacemit_camera CONFIG REQUIRED)
# A cached package directory from another SDK bypasses NO_DEFAULT_PATH.
unset(spacemit_vslam_DIR CACHE)
find_package(spacemit_vslam CONFIG REQUIRED COMPONENTS functional status map_io trajectory_export
    PATHS "${SPACEMIT_SDK_PREFIX}" NO_DEFAULT_PATH)
spacemit_check_sdk_headers("${spacemit_vslam_INCLUDE_DIR}" spacemit_vslam.h)

set(vio_sdk spacemit_vslam::spacemit_vslam)
if(spacemit_vslam_cosplace_FOUND AND TARGET spacemit_vslam::place)
    set(vio_sdk spacemit_vslam::place)
endif()

add_library(vio_component SHARED
  src/frame_recorder.cpp
  src/imu_propagator.cpp
  src/vio_node.cpp)
target_link_libraries(vio_component
  ${vio_sdk}
  "${MPP_LIBRARY}"
  yaml-cpp
  Eigen3::Eigen spacemit_camera::clock)
ament_target_dependencies(vio_component
  rclcpp rclcpp_components sensor_msgs std_msgs nav_msgs geometry_msgs message_filters
  mpp_msgs tf2_ros common visualization_msgs std_srvs)
target_include_directories(vio_component BEFORE PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include" "${MPP_INCLUDE_DIR}")
rclcpp_components_register_node(
  vio_component
  PLUGIN "vio::RobotVioNode"
  EXECUTABLE vio_node
  EXECUTOR MultiThreadedExecutor)

install(TARGETS vio_component
  LIBRARY DESTINATION lib)

# Independent saved-map relocalization. It shares the calibration and DMA
# import code with the tracker but runs as its own process.
add_executable(relocalization_node src/relocalization_node.cpp)
if(spacemit_vslam_cosplace_FOUND AND TARGET spacemit_vslam::place)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
  add_executable(build_localization_map src/build_localization_map.cpp)
  target_include_directories(build_localization_map PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(build_localization_map PRIVATE spacemit_vslam::place
    yaml-cpp Eigen3::Eigen spacemit_camera::clock ${OpenCV_LIBS})
  install(TARGETS build_localization_map DESTINATION lib/${PROJECT_NAME})
  target_compile_definitions(relocalization_node PRIVATE SPACEMIT_VSLAM_HAS_COSPLACE=1)
else()
  target_compile_definitions(relocalization_node PRIVATE SPACEMIT_VSLAM_HAS_COSPLACE=0)
endif()
target_link_libraries(relocalization_node
  ${vio_sdk}
  "${MPP_LIBRARY}"
  yaml-cpp
  Eigen3::Eigen spacemit_camera::clock)
ament_target_dependencies(relocalization_node
  rclcpp std_msgs nav_msgs message_filters mpp_msgs)
target_include_directories(relocalization_node BEFORE PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include" "${MPP_INCLUDE_DIR}")
install(TARGETS relocalization_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  foreach(test_name IN ITEMS query_schedule_test tracking_mode_test rotation_bridge_queue_test)
    add_executable(${test_name} test/${test_name}.cpp)
    target_include_directories(${test_name} PRIVATE include)
    target_compile_options(${test_name} PRIVATE -UNDEBUG)
    add_test(NAME ${test_name} COMMAND ${test_name})
  endforeach()
endif()

ament_package()
