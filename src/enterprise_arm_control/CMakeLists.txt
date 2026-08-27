cmake_minimum_required(VERSION 3.16)
project(enterprise_arm_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(enterprise_arm_interfaces REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED src/trajectory_validator.cpp src/safety_state_machine.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} yaml-cpp)
ament_target_dependencies(${PROJECT_NAME} yaml_cpp_vendor)

add_executable(safety_supervisor src/safety_supervisor.cpp)
target_link_libraries(safety_supervisor ${PROJECT_NAME})
ament_target_dependencies(safety_supervisor builtin_interfaces enterprise_arm_interfaces
  lifecycle_msgs rclcpp rclcpp_lifecycle std_srvs trajectory_msgs)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} safety_supervisor
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_trajectory_validator test/test_trajectory_validator.cpp)
  target_link_libraries(test_trajectory_validator ${PROJECT_NAME})
  target_compile_definitions(test_trajectory_validator PRIVATE
    LIMITS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../enterprise_arm_description/config/joint_limits.yaml")
  ament_add_gtest(test_safety_state_machine test/test_safety_state_machine.cpp)
  target_link_libraries(test_safety_state_machine ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
