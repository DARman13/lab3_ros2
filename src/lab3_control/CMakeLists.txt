cmake_minimum_required(VERSION 3.8)
project(lab3_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)

# Вузол симуляції затримок
add_executable(delay_sim src/delay_sim.cpp)
target_include_directories(delay_sim PRIVATE include)
ament_target_dependencies(delay_sim rclcpp)

# Апаратний інтерфейс (плагін)
add_library(sim_joint_hardware SHARED src/sim_joint_hardware.cpp)
target_include_directories(sim_joint_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(sim_joint_hardware hardware_interface pluginlib rclcpp rclcpp_lifecycle)

# Контролер (плагін)
add_library(p_position_controller SHARED src/p_position_controller.cpp)
target_include_directories(p_position_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(p_position_controller controller_interface pluginlib rclcpp
  rclcpp_lifecycle std_msgs)

pluginlib_export_plugin_description_file(hardware_interface sim_joint_hardware_plugin.xml)
pluginlib_export_plugin_description_file(controller_interface controller_plugins.xml)

install(TARGETS delay_sim DESTINATION lib/${PROJECT_NAME})
install(TARGETS sim_joint_hardware p_position_controller
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/plot_results.py DESTINATION lib/${PROJECT_NAME})

ament_package()
