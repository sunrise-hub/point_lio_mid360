cmake_minimum_required(VERSION 3.8)
project(opponent_tracker)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(vehicle_tracking_interfaces REQUIRED)

add_library(tracking_core STATIC src/candidateManager.cpp src/vehicleTracker.cpp src/kalmanFilter.cpp)
target_compile_features(tracking_core PUBLIC cxx_std_17)
ament_target_dependencies(tracking_core pcl_conversions vehicle_tracking_interfaces)

add_library(extraction_core STATIC src/cloudExtraction.cpp src/fieldRegions.cpp src/blockDetector.cpp
    src/geometry/fieldGeometry.cpp)
target_compile_features(extraction_core PUBLIC cxx_std_17)
ament_target_dependencies(extraction_core pcl_conversions vehicle_tracking_interfaces)

add_executable(opponent_tracker
      src/main.cpp
      src/bodyCloudTransform.cpp
      src/motionUndistorter.cpp
      src/priorMap.cpp
      src/extractionDisplay.cpp
      src/pipelineDebug.cpp
)
target_compile_features(opponent_tracker PRIVATE cxx_std_17)
target_link_libraries(opponent_tracker tracking_core extraction_core)

ament_target_dependencies(
  opponent_tracker
  rclcpp
  nav_msgs
  sensor_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  visualization_msgs
  pcl_conversions
  vehicle_tracking_interfaces
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_extraction test/test_extraction.cpp)
  target_include_directories(test_extraction PRIVATE src)
  target_link_libraries(test_extraction extraction_core)
  ament_add_gtest(test_field_geometry test/test_field_geometry.cpp)
  target_include_directories(test_field_geometry PRIVATE src)
  target_link_libraries(test_field_geometry extraction_core)
  ament_add_gtest(test_block_detector test/test_block_detector.cpp)
  target_include_directories(test_block_detector PRIVATE src)
  target_link_libraries(test_block_detector extraction_core)
  ament_add_gtest(test_motion_undistorter test/test_motion_undistorter.cpp src/motionUndistorter.cpp)
  target_include_directories(test_motion_undistorter PRIVATE src)
  ament_target_dependencies(test_motion_undistorter pcl_conversions)
  ament_add_gtest(test_vehicle_tracker test/test_vehicle_tracker.cpp)
  target_include_directories(test_vehicle_tracker PRIVATE src)
  target_link_libraries(test_vehicle_tracker tracking_core)

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  TARGETS opponent_tracker
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES src/XYZI.pcd DESTINATION share/${PROJECT_NAME}/maps)

ament_package()
