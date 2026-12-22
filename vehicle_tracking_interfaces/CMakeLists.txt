cmake_minimum_required(VERSION 3.8)
project(vehicle_tracking_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrackedVehicle.msg"
  "msg/TrackedVehicles.msg"
  "msg/BlockPosition.msg"
  "msg/TransferZone.msg"
  DEPENDENCIES std_msgs
)

# rosidl exports include/${PROJECT_NAME} as the package include root.
install(FILES src/vehicle_ids.hpp DESTINATION include/${PROJECT_NAME}/${PROJECT_NAME}/src)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
